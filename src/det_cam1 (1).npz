"""Joint two-camera bundle adjustment of the pendulum rigid body, for any set of body markers.

Geometry in the cam1 frame (x right, y down, z forward); lengths in sides of the reference marker (the first in MARKERS).
The body rotates about a fixed axis by theta(t), shared by the cameras (cam2 frame j <-> cam1 frame j (1 + rate) + delta; the two phones' clocks differ slightly in rate).
Parameters: f and radial distortion of each camera, cam2 pose, axis (n, c), pose and side of each body marker at theta = 0,
theta at every cam1 frame.  Usage: bundle.py <out dir>   (needs det_cam*.npz and video.npz from track.py)
"""
import sys, itertools, cv2, numpy as np
from scipy.optimize import least_squares
from scipy.sparse import coo_matrix
from fscan import SQ, ippe
from pendulum import rot, corners3d, W, H

MARKERS = [("c6x6", 126, (1, 2)), ("c7x7", 28, (1,)), ("c7x7", 0, (2,))]   # (detector array, id, cameras that see it)
NG = 16 + 7 * len(MARKERS)   # f1 f2 k1 k2 | r21 t21 | n c | per marker: rvec t side

def unpack(p):
    g = dict(f1=p[0], f2=p[1], k1=p[2], k2=p[3], R21=cv2.Rodrigues(p[4:7])[0], t21=p[7:10], n=p[10:13] / np.linalg.norm(p[10:13]), c=p[13:16])
    g["markers"] = {m[1]: (p[16 + 7 * i: 22 + 7 * i], p[22 + 7 * i]) for i, m in enumerate(MARKERS)}
    return g
def ref_corners(pose, s=1.0): return s * SQ @ cv2.Rodrigues(pose[:3])[0].T + pose[3:6]
def pose_of(X):
    x = X[1] - X[0]; y = X[0] - X[3]; x = x / np.linalg.norm(x); y = y - x * (x @ y); y /= np.linalg.norm(y)
    return np.r_[cv2.Rodrigues(np.c_[x, y, np.cross(x, y)])[0].ravel(), X.mean(0)]
def body(X0, n, c, th): return (X0 - c) @ np.swapaxes(rot(n, th), -1, -2) + c
def proj(X, f, k=0.0):
    x = X[..., :2] / X[..., 2:]; return f * x * (1 + k * (x ** 2).sum(-1, keepdims=True)) + [W / 2, H / 2]
def to_cam2(X, g): return (X - g["t21"]) @ g["R21"]

class Problem:
    def __init__(self, dets, delta, rate=0.0):
        self.N = len(dets[1]["c6x6"]); self.obs = {}
        for key, mid, cams in MARKERS:
            for cam in cams:
                c = dets[cam][key][:, mid].astype(float); idx = np.flatnonzero(~np.isnan(c[:, 0, 0]))
                pos = idx.astype(float) if cam == 1 else idx * (1 + rate) + delta   # cam2 frame j <-> cam1 frame j (1 + rate) + delta
                keep = (pos >= 0) & (pos <= self.N - 1); idx, pos = idx[keep], pos[keep]
                i0 = np.minimum(np.floor(pos).astype(int), self.N - 2); self.obs[cam, mid] = dict(idx=idx, c=c[idx], i0=i0, w=pos - i0)
    def observed(self):
        m = np.zeros(self.N, bool)
        for o in self.obs.values(): m[o["i0"]] = True; m[o["i0"] + 1] |= o["w"] > 0
        return m
    def model(self, p, key):
        g = unpack(p); cam, mid = key; o = self.obs[key]; th = p[NG:]; pose, s = g["markers"][mid]
        X = body(ref_corners(pose, s), g["n"], g["c"], (1 - o["w"]) * th[o["i0"]] + o["w"] * th[o["i0"] + 1])
        return proj(X, g["f1"], g["k1"]) if cam == 1 else proj(to_cam2(X, g), g["f2"], g["k2"])
    def residuals(self, p):
        r = [(self.model(p, k) - self.obs[k]["c"]).ravel() for k in self.obs]; g = unpack(p)
        r.append([10 * (g["c"] - self.c0) @ g["n"], 10 * (np.linalg.norm(p[10:13]) - 1), 100 * (p[22] - 1)])  # gauges: centre along axis, |n| = 1, reference side = 1
        return np.concatenate(r)
    def sparsity(self):
        rows, cols, r0 = [], [], 0
        for o in self.obs.values():
            m = len(o["idx"]) * 8; rr = np.arange(r0, r0 + m)
            for j in range(NG): rows.append(rr); cols.append(np.full(m, j))
            for i in (o["i0"], o["i0"] + 1): rows.append(rr); cols.append(NG + np.repeat(i, 8))
            r0 += m
        for j in range(NG): rows.append(np.arange(r0, r0 + 3)); cols.append(np.full(3, j))
        return coo_matrix((np.ones(sum(map(len, rows)), int), (np.concatenate(rows), np.concatenate(cols))), shape=(r0 + 3, NG + self.N)).tocsr()
    def solve(self, p0, nfev=80):
        self.c0 = p0[13:16].copy()
        return least_squares(self.residuals, p0, jac_sparsity=self.sparsity(), x_scale="jac", loss="soft_l1", f_scale=1.0, max_nfev=nfev)

def initial(v, dets, sols, s_small=0.5):
    g1, g2, f1, f2, delta = v["g1"], v["g2"], float(v["f1"]), float(v["f2"]), float(v["delta"])
    N = len(dets[1]["c6x6"]); th1, th2 = v["th1"], v["th2"]
    pos = np.arange(len(th2)) + delta; ok = (pos >= 0) & (pos <= N - 1)
    th2on1 = np.full(N, np.nan); th2on1[np.round(pos[ok]).astype(int)] = th2[ok]
    sgn = np.sign(np.nansum((th2on1 - np.nanmedian(th2on1)) * (th1 - np.nanmedian(th1))))
    if sgn < 0: g2 = g2.copy(); g2[:3] *= -1; th2on1 = -th2on1          # same rotation sense in both cameras
    d = np.nanmedian(th2on1 - th1)
    th = np.where(np.isnan(th1), th2on1 - d, th1); th = np.interp(np.arange(N), np.flatnonzero(~np.isnan(th)), th[~np.isnan(th)])
    A = pose_of(corners3d(g1, 0.0)); B = pose_of(corners3d(g2, d))
    RA, RB = cv2.Rodrigues(A[:3])[0], cv2.Rodrigues(B[:3])[0]; R21 = RA @ RB.T; t21 = A[3:] - R21 @ B[3:]
    p = [f1, f2, 0, 0, *cv2.Rodrigues(R21)[0].ravel(), *t21, *g1[:3], *g1[3:6], *A, 1.0]
    for (key, mid, cams), sol in zip(MARKERS[1:], sols):
        cam = cams[0]; f = f1 if cam == 1 else f2; c = dets[cam][key][:, mid]
        pos = np.arange(len(c)) if cam == 1 else np.arange(len(c)) + delta
        idx = np.flatnonzero(~np.isnan(c[:, 0, 0]) & (pos >= 0) & (pos <= N - 1)); i = idx[len(idx) // 2]
        R, t, _ = ippe(c[i][None], np.array([[f, 0, W / 2], [0, f, H / 2], [0, 0, 1.]]))
        X = s_small * (SQ @ R[0, sol].T + t[0, sol])
        if cam == 2: X = X @ R21.T + t21
        p += [*pose_of(body(X, g1[:3], g1[3:6], np.array([-np.interp(pos[i], np.arange(N), th)]))[0]), s_small]
    return np.r_[p, th]

def sync(v):
    """Linear camera-to-camera frame map from the per-camera pendulum angles, fitted in 5 segments."""
    import pandas as pd
    a1, a2 = (pd.Series(np.degrees(v[k])).interpolate(limit=8).values.copy() for k in ("th1", "th2")); a1 -= np.nanmedian(a1); a2 -= np.nanmedian(a2)
    mid, off = [], []
    for sgm in np.array_split(np.flatnonzero(~np.isnan(a2)), 5):
        best = (np.inf, 0)
        for dl in np.arange(float(v["delta"]) - 4, float(v["delta"]) + 4, 0.05):
            x = np.interp(sgm + dl, np.arange(len(a1)), a1, left=np.nan, right=np.nan); m = ~np.isnan(x) & ~np.isnan(a2[sgm])
            e = np.sqrt(np.mean((x[m] - a2[sgm][m] - np.median(x[m] - a2[sgm][m])) ** 2))
            if e < best[0]: best = (e, dl)
        mid.append(sgm.mean()); off.append(best[1])
    rate, delta = np.polyfit(mid, off, 1); return float(delta), float(rate)

if __name__ == "__main__":
    np.set_printoptions(precision=3, suppress=True, linewidth=200)
    out = sys.argv[1]; v = np.load(out + "/video.npz"); dets = {c: np.load(f"{out}/det_cam{c}.npz") for c in (1, 2)}
    delta, rate = sync(v); p0 = np.load(out + "/bundle_const_offset.npz")["p"]; p0[NG:] = np.interp(np.arange(len(p0) - NG), np.flatnonzero(~np.isnan(p0[NG:])), p0[NG:][~np.isnan(p0[NG:])])
    best = None
    for dr in (0.0, -1e-4, 1e-4):
        r = rate + dr; d = delta - dr * 3500; pr = Problem(dets, d, r); sol = pr.solve(p0, 60); g = unpack(sol.x)
        err = {f"cam{k[0]}-{k[1]}": round(float(np.sqrt(np.median(((pr.model(sol.x, k) - pr.obs[k]["c"]) ** 2).sum(-1)))), 2) for k in pr.obs}
        print(f"offset {d:.2f} + {r*1e4:.2f}e-4 * frame: cost {sol.cost:.0f} nfev {sol.nfev} f {g['f1']:.0f} {g['f2']:.0f} k {g['k1']:.3f} {g['k2']:.3f} sides", {m: round(float(x), 3) for m, (_, x) in g["markers"].items()}, "median corner err px", err, flush=True)
        if best is None or sol.cost < best[0].cost: best = (sol, d, r, pr)
    sol, d, r, pr = best; p = sol.x; p[NG:][~pr.observed()] = np.nan
    np.savez(out + "/bundle.npz", p=p, delta=d, rate=r)
