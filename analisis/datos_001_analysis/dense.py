"""Locate every marker in every frame from all its visible points (internal grid and outer edge), not from 4 detected corners.

For each marker the known bit pattern (blurred) is aligned to the image by optimising the homography, parametrised by the
positions of the 4 corners, with a robust loss so that occluded parts are ignored. The sample grid covers the marker plus
half a cell of the white margin around it, so the outer edge contributes too.
Moving markers (29, 28): one alignment per frame, started from the projection of the bundle model (so frames where the
detector failed are also used). Static markers (0, 86 / 80): one alignment on the temporal median image.
"""
import sys, glob, time, cv2, numpy as np
from multiprocessing import Pool
from scipy.optimize import least_squares
from bundle import unpack, ref_corners, body, proj, to_cam2, NG

UV = np.float32([[-.5, .5], [.5, .5], [.5, -.5], [-.5, -.5]])  # TL, TR, BR, BL; u right, v up; side = 1
DICTS = {6: cv2.aruco.DICT_6X6_50, 7: cv2.aruco.DICT_7X7_100}
STATIC = {1: ((0, 6), (86, 7)), 2: ((0, 6), (80, 7))}
_tpl = {}

def template(mid, bits, sigma, r=16, pad=2):
    """Ideal marker with black border and white margin, blurred by sigma [cells]. Returns (image, cells, r, pad)."""
    key = (mid, bits, sigma)
    if key not in _tpl:
        n = bits + 2
        img = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(DICTS[bits]), mid, n * r).astype(np.float32)
        img = cv2.copyMakeBorder(img, pad * r, pad * r, pad * r, pad * r, cv2.BORDER_CONSTANT, value=255)
        _tpl[key] = cv2.GaussianBlur(img, (0, 0), sigma * r)
    return _tpl[key]

def grid(bits, m, extra_cells=0.5):
    n = bits + 2; lim = .5 + extra_cells / n
    u, v = np.meshgrid(np.linspace(-lim, lim, m), np.linspace(lim, -lim, m))
    return u, v, np.stack([u, v, np.ones_like(u)], -1)

def z(a):
    s = a.std(); return (a - a.mean()) / (s if s > 1e-6 else 1.0)

def align(gray, c0, mid, bits, sigmas=(0.5, 0.3), m=48, extra=0.5):
    """Refine corners c0 (4,2) on a float32 gray image, coarse to fine over the template blur sigmas [cells].
    Returns corners, correlation at the last sigma. Corner offsets are the parameters, so finite-difference steps are ~0.05 px."""
    n = bits + 2; u, v, uv1 = grid(bits, m, extra)
    x0, y0 = np.floor(c0.min(0) - 60).astype(int); x1, y1 = np.ceil(c0.max(0) + 60).astype(int)
    x0, y0 = max(x0, 0), max(y0, 0); off = np.array([x0, y0], np.float32); r, pad = 16, 2
    c = np.asarray(c0, float).copy(); corr = -1.0
    for sigma in sigmas:
        crop = cv2.GaussianBlur(gray[y0:y1, x0:x1], (0, 0), max(0.6, 0.5 * sigma * np.linalg.norm(c[0] - c[2]) / (n * 1.41)))
        tz = z(cv2.remap(template(mid, bits, sigma), (((u + .5) * n + pad) * r - .5).astype(np.float32), (((.5 - v) * n + pad) * r - .5).astype(np.float32), cv2.INTER_LINEAR))
        def sample(d, c=c):
            Hm = cv2.getPerspectiveTransform(UV, (c + d.reshape(4, 2) - off).astype(np.float32)); q = uv1 @ Hm.T
            return cv2.remap(crop, (q[..., 0] / q[..., 2]).astype(np.float32), (q[..., 1] / q[..., 2]).astype(np.float32), cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
        sol = least_squares(lambda d: (z(sample(d)) - tz).ravel(), np.zeros(8), loss="soft_l1", f_scale=0.7, diff_step=0.05, max_nfev=40)
        corr = float((z(sample(sol.x)) * tz).mean()); c = c + sol.x.reshape(4, 2)
    return c, corr

def align_multistart(gray, c0, mid, bits, **kw):
    """For badly initialised (static, partly occluded) markers: several starts, keep the best correlation."""
    rng = np.random.default_rng(0); best = None
    for k in range(12):
        ctr = c0.mean(0); start = c0 if k == 0 else ctr + (c0 - ctr) * rng.uniform(0.9, 1.25) + rng.normal(0, 4, (4, 2))
        c, corr = align(gray, start, mid, bits, **kw)
        if best is None or corr > best[1]: best = (c, corr)
    return best

def predicted(p, delta, cam, n_frames):
    """Model corners of markers 29 and 28 in every frame of a camera, and whether each marker faces the camera."""
    g = unpack(p); th = p[NG:]
    if cam == 2:
        pos = np.arange(n_frames) + delta; i0 = np.clip(np.floor(pos).astype(int), 0, len(th) - 2); w = pos - i0
        th = np.where((pos >= 0) & (pos <= len(th) - 1), (1 - w) * th[i0] + w * th[i0 + 1], np.nan)
    else:
        th = th[:n_frames]
    out = {}
    for mid, pose, s in ((29, g["A"], 1.0), (28, g["M"], g["s28"])):
        X = body(ref_corners(pose, s), g["n"], g["c"], np.nan_to_num(th))
        if cam == 2: X = to_cam2(X, g)
        ctr = X.mean(1); nrm = np.cross(X[:, 1] - X[:, 0], X[:, 0] - X[:, 3]); nrm /= np.linalg.norm(nrm, axis=1)[:, None]
        facing = -(nrm * ctr).sum(1) / np.linalg.norm(ctr, axis=1)      # cos of the viewing angle
        px = proj(X, g["f1"] if cam == 1 else g["f2"], g["k1"] if cam == 1 else g["k2"])
        px[np.isnan(th)] = np.nan
        out[mid] = (px, facing)
    return out

def median_image(path, n=41):
    cap = cv2.VideoCapture(path); N = int(cap.get(cv2.CAP_PROP_FRAME_COUNT)); fr = []
    for i in np.linspace(0, N - 10, n).astype(int):
        cap.set(cv2.CAP_PROP_POS_FRAMES, int(i)); fr.append(cv2.cvtColor(cap.read()[1], cv2.COLOR_BGR2GRAY))
    return np.median(fr, 0).astype(np.float32)

def run_static(args):
    cam, path, out = args; det = np.load(f"{out}/det_cam{cam}.npz"); med = median_image(path); res = {}
    for mid, bits in STATIC[cam]:
        c = det[f"c{bits}x{bits}"][:, mid]; c = c[~np.isnan(c[:, 0, 0])]; m0 = np.median(c, 0); c0 = np.median(c[np.abs(c - m0).max((1, 2)) < 3], 0).astype(float)
        res[f"s{mid}"], res[f"scorr{mid}"] = align_multistart(med, c0, mid, bits, sigmas=(1.2, 0.8, 0.5, 0.3, 0.2), m=90)
    np.savez(f"{out}/static_cam{cam}.npz", **res)
    return cam, {k: round(float(v), 3) for k, v in res.items() if k.startswith("scorr")}

def run(args):
    cam, path, out = args
    b = np.load(out + "/bundle0.npz"); det = np.load(f"{out}/det_cam{cam}.npz"); N = len(det["c6x6"])
    pred = predicted(b["p"], float(b["delta"]), cam, N)
    cap = cv2.VideoCapture(path); res = {mid: (np.full((N, 4, 2), np.nan), np.full(N, np.nan)) for mid in (29, 28)}
    for i in range(N):
        ok, frame = cap.read()
        if not ok: break
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY).astype(np.float32)
        for mid in (29, 28):
            px, facing = pred[mid]; c0 = px[i]
            dc = det["c6x6"][i, mid]
            if np.isnan(c0[0, 0]) and not np.isnan(dc[0, 0]): c0 = dc.astype(float)      # no model angle: start from the detector
            if np.isnan(c0[0, 0]) or (np.isnan(dc[0, 0]) and facing[i] < 0.17): continue  # not visible (more than ~80 deg oblique)
            if c0.min() < 20 or c0[:, 0].max() > 1900 or c0[:, 1].max() > 1060: continue
            res[mid][0][i], res[mid][1][i] = align(gray, c0, mid, 6)
    st = np.load(f"{out}/static_cam{cam}.npz")
    np.savez_compressed(f"{out}/dense_cam{cam}.npz", c29=res[29][0], corr29=res[29][1], c28=res[28][0], corr28=res[28][1], **{k: st[k] for k in st.files})
    return cam

if __name__ == "__main__":
    data, out = sys.argv[1], sys.argv[2]; t0 = time.time()
    jobs = [(i + 1, p, out) for i, p in enumerate(sorted(glob.glob(data + "/camara_*.mp4")))]
    with Pool(2) as pool:
        print(pool.map(run_static, jobs), flush=True)
        if len(sys.argv) > 3 and sys.argv[3] == "static": sys.exit()
        pool.map(run, jobs)
    for cam in (1, 2):
        d = np.load(f"{out}/dense_cam{cam}.npz"); det = np.load(f"{out}/det_cam{cam}.npz")
        for mid in (29, 28):
            corr = d[f"corr{mid}"]; dc = det["c6x6"][:, mid]; both = ~np.isnan(corr) & ~np.isnan(dc[:, 0, 0])
            diff = np.linalg.norm(d[f"c{mid}"][both] - dc[both], axis=2)
            print(f"cam{cam} marker {mid}: aligned {np.sum(~np.isnan(corr))} frames (detector {np.sum(~np.isnan(dc[:, 0, 0]))}); correlation percentiles 1/10/50: {np.nanpercentile(corr, [1, 10, 50]).round(3)}; "
                  f"corr>0.8: {np.sum(corr > 0.8)}; vs detector corners median {np.median(diff):.2f} px, p95 {np.percentile(diff, 95):.2f} px")
        print(f"cam{cam} static:", {k: round(float(d[k]), 3) for k in d.files if k.startswith("scorr")})
    print("time", time.time() - t0)
