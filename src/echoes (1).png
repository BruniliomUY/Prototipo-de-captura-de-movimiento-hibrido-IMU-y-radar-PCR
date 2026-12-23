"""Joint two-camera bundle adjustment of the pendulum rigid body (markers 29 and 28, both seen by both cameras).

Geometry is expressed in the cam1 frame (x right, y down, z forward); lengths in units of the side of marker 29.
The body rotates about a fixed axis by theta(t); theta is shared by the cameras (cam2 frame j <-> cam1 frame j + delta).
Parameters: f and radial distortion k of each camera, cam2 pose, axis (n, c), poses of markers 29 and 28 at theta = 0,
side of marker 28, and theta at every cam1 frame.
"""
import sys, cv2, numpy as np
from scipy.optimize import least_squares
from scipy.sparse import coo_matrix
from fscan import SQ, ippe
from pendulum import rot, corners3d, W, H

NG = 29  # f1 f2 | k1 k2 | r21 t21 | n c | A(6) | M(6) | s28
def unpack(p):
    return dict(f1=p[0], f2=p[1], k1=p[2], k2=p[3], R21=cv2.Rodrigues(p[4:7])[0], t21=p[7:10], n=p[10:13] / np.linalg.norm(p[10:13]),
                c=p[13:16], A=p[16:22], M=p[22:28], s28=p[28])

def ref_corners(pose, s=1.0):
    """Corners (4,3) of a square marker of side s with pose (rvec, t)."""
    return s * SQ @ cv2.Rodrigues(pose[:3])[0].T + pose[3:6]

def pose_of(X):
    """Pose (rvec, t) of a square from its 4 corners (TL, TR, BR, BL)."""
    x = X[1] - X[0]; y = X[0] - X[3]; x = x / np.linalg.norm(x); y = y - x * (x @ y); y /= np.linalg.norm(y)
    return np.r_[cv2.Rodrigues(np.c_[x, y, np.cross(x, y)])[0].ravel(), X.mean(0)]

def body(X0, n, c, th):
    """Rotate reference points X0 (K,3) about the axis by th (N,) -> (N,K,3)."""
    return (X0 - c) @ np.swapaxes(rot(n, th), -1, -2) + c

def proj(X, f, k=0.0):
    x = X[..., :2] / X[..., 2:]
    return f * x * (1 + k * (x ** 2).sum(-1, keepdims=True)) + [W / 2, H / 2]

def to_cam2(X, g):
    return (X - g["t21"]) @ g["R21"]

class Problem:
    def __init__(self, det1, det2, delta):
        self.N = len(det1["c6x6"]); self.obs = {}
        for cam, det in ((1, det1), (2, det2)):
            for mid in (29, 28):
                c = det["c6x6"][:, mid].astype(float); idx = np.flatnonzero(~np.isnan(c[:, 0, 0]))
                pos = idx.astype(float) if cam == 1 else idx + delta   # position on the cam1 frame axis
                keep = (pos >= 0) & (pos <= self.N - 1); idx, pos = idx[keep], pos[keep]
                i0 = np.minimum(np.floor(pos).astype(int), self.N - 2)
                self.obs[cam, mid] = dict(idx=idx, c=c[idx], i0=i0, w=pos - i0)
    def observed(self):
        m = np.zeros(self.N, bool)
        for o in self.obs.values(): m[o["i0"]] = True; m[o["i0"] + 1] |= o["w"] > 0
        return m
    def model(self, p, key):
        g = unpack(p); cam, mid = key; o = self.obs[key]; th = p[NG:]
        X0 = ref_corners(g["A"]) if mid == 29 else ref_corners(g["M"], g["s28"])
        X = body(X0, g["n"], g["c"], (1 - o["w"]) * th[o["i0"]] + o["w"] * th[o["i0"] + 1])
        return proj(X, g["f1"], g["k1"]) if cam == 1 else proj(to_cam2(X, g), g["f2"], g["k2"])
    def residuals(self, p):
        r = [(self.model(p, k) - self.obs[k]["c"]).ravel() for k in self.obs]
        g = unpack(p)
        r.append([10 * (g["c"] - self.c0) @ g["n"], 10 * (np.linalg.norm(p[10:13]) - 1)])  # gauge: centre along the axis, |n| = 1
        return np.concatenate(r)
    def sparsity(self):
        rows, cols, r0 = [], [], 0
        for o in self.obs.values():
            m = len(o["idx"]) * 8; rr = np.arange(r0, r0 + m)
            for j in range(NG): rows.append(rr); cols.append(np.full(m, j))
            for i in (o["i0"], o["i0"] + 1): rows.append(rr); cols.append(NG + np.repeat(i, 8))
            r0 += m
        for j in range(NG): rows.append(np.array([r0, r0 + 1])); cols.append(np.array([j, j]))
        return coo_matrix((np.ones(sum(map(len, rows)), int), (np.concatenate(rows), np.concatenate(cols))), shape=(r0 + 2, NG + self.N)).tocsr()
    def solve(self, p0, nfev=300):
        self.c0 = p0[13:16].copy()
        return least_squares(self.residuals, p0, jac_sparsity=self.sparsity(), x_scale="jac", loss="soft_l1", f_scale=1.0, max_nfev=nfev)

def dense_as_det(out, cam, min_corr=0.8):
    """Corners from the all-points alignment (dense.py) in the layout of the detector files; frames below min_corr are dropped."""
    d = np.load(f"{out}/dense_cam{cam}.npz"); c = np.full((len(d["c29"]), 100, 4, 2), np.nan)
    for mid in (29, 28):
        ok = d[f"corr{mid}"] > min_corr; c[ok, mid] = d[f"c{mid}"][ok]
    return {"c6x6": c}

def delta_frames(v):
    """Frame offset between cameras from the per-camera pendulum angles."""
    a1, a2 = v["ang1"], v["ang2"]; best = (np.inf, 0)
    for d in np.arange(74, 84, 0.05):
        x = np.interp(np.arange(len(a2)) + d, np.arange(len(a1)), a1, left=np.nan, right=np.nan)
        e = np.sqrt(np.nanmean((x - a2 - np.nanmedian(x - a2)) ** 2))
        if e < best[0]: best = (e, d)
    return best[1]

def initial(v, det1, delta, sol28, s28=1.0):
    """Initial parameters from the per-camera single-marker fits (video.npz)."""
    g1, g2, f1, f2 = v["g1"], v["g2"], float(v["f1"]), float(v["f2"])
    N = len(det1["c6x6"]); th1 = np.radians(v["th1"]); th2 = np.radians(v["th2"])
    pos = np.arange(len(th2)) + delta; ok = (pos >= 0) & (pos <= N - 1)
    th2on1 = np.full(N, np.nan); th2on1[np.round(pos[ok]).astype(int)] = th2[ok]
    d = np.nanmedian(th2on1 - th1)                        # theta2 = theta1 + d
    th = np.where(np.isnan(th1), th2on1 - d, th1); th = np.interp(np.arange(N), np.flatnonzero(~np.isnan(th)), th[~np.isnan(th)])
    A = pose_of(corners3d(g1, 0.0)); B = pose_of(corners3d(g2, d))   # the same marker at theta = 0 seen in cam1 and in cam2
    RA, RB = cv2.Rodrigues(A[:3])[0], cv2.Rodrigues(B[:3])[0]
    R21 = RA @ RB.T; t21 = A[3:] - R21 @ B[3:]
    c28 = det1["c6x6"][:, 28]; idx = np.flatnonzero(~np.isnan(c28[:, 0, 0]) & ~np.isnan(th1)); i = idx[len(idx) // 2]
    R, t, _ = ippe(c28[i][None], np.array([[f1, 0, W / 2], [0, f1, H / 2], [0, 0, 1.]]))
    X = s28 * (SQ @ R[0, sol28].T + t[0, sol28])
    M = pose_of(body(X, g1[:3], g1[3:6], np.array([-th[i]]))[0])
    return np.r_[f1, f2, 0, 0, cv2.Rodrigues(R21)[0].ravel(), t21, g1[:3], g1[3:6], A, M, s28, th]

if __name__ == "__main__":
    np.set_printoptions(precision=3, suppress=True, linewidth=200)
    out = sys.argv[1]; v = np.load(out + "/video.npz")
    dense = len(sys.argv) > 2 and sys.argv[2] == "dense"   # second pass: corners from dense.py instead of the detector
    det1, det2 = (dense_as_det(out, 1), dense_as_det(out, 2)) if dense else (np.load(out + "/det_cam1.npz"), np.load(out + "/det_cam2.npz"))
    delta = delta_frames(v); pr = Problem(det1, det2, delta); best = None
    for sol28 in (0, 1):
        sol = pr.solve(initial(v, det1, delta, sol28)); g = unpack(sol.x)
        err = {f"cam{k[0]}-{k[1]}": round(float(np.sqrt(np.median(((pr.model(sol.x, k) - pr.obs[k]["c"]) ** 2).sum(-1)))), 2) for k in pr.obs}
        print(f"delta {delta:.2f} sol28 {sol28}: cost {sol.cost:.0f} nfev {sol.nfev} status {sol.status} f {g['f1']:.0f} {g['f2']:.0f} k {g['k1']:.3f} {g['k2']:.3f} s28 {g['s28']:.3f} median corner err px", err, flush=True)
        if best is None or sol.cost < best.cost: best = sol
    p = best.x; p[NG:][~pr.observed()] = np.nan
    np.savez(out + ("/bundle.npz" if dense else "/bundle0.npz"), p=p, delta=delta)
