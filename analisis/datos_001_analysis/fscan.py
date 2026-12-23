"""Raw IPPE pose of pendulum marker 29 for a range of focal lengths: is the trajectory a planar circle?"""
import sys, cv2, numpy as np
np.set_printoptions(precision=3, suppress=True, linewidth=200)
SQ = np.array([[-1, 1, 0], [1, 1, 0], [1, -1, 0], [-1, -1, 0]], np.float32) / 2

def ippe(c, K):
    """Both IPPE solutions for every frame: R (T,2,3,3), t (T,2,3), err (T,2)."""
    T = len(c); R = np.full((T, 2, 3, 3), np.nan); t = np.full((T, 2, 3), np.nan); e = np.full((T, 2), np.nan)
    for i in np.flatnonzero(~np.isnan(c[:, 0, 0])):
        n, rv, tv, er = cv2.solvePnPGeneric(SQ, c[i].astype(np.float64), K, None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        for j in range(n):
            R[i, j] = cv2.Rodrigues(rv[j])[0]; t[i, j] = tv[j].ravel(); e[i, j] = er[j, 0]
    return R, t, e

def circle(p):
    """Fit plane + circle to points (N,3). Returns centre, normal, radius, rms out-of-plane, rms radial."""
    m = p.mean(0); u, s, vt = np.linalg.svd(p - m); n = vt[2]
    q = (p - m) @ vt[:2].T
    A = np.c_[2 * q, np.ones(len(q))]; x = np.linalg.lstsq(A, (q ** 2).sum(1), rcond=None)[0]
    r = np.sqrt(x[2] + x[0] ** 2 + x[1] ** 2)
    return m + x[:2] @ vt[:2], n, r, np.sqrt((((p - m) @ n) ** 2).mean()), np.sqrt(((np.linalg.norm(q - x[:2], axis=1) - r) ** 2).mean())

if __name__ == "__main__":
    for cam in (1, 2):
        d = np.load(f"{sys.argv[1]}/det_cam{cam}.npz"); c = d["c6x6"][::4, 29]
        c = c[~np.isnan(c[:, 0, 0])]
        print("cam", cam)
        for f in (900, 1100, 1300, 1500, 1800, 2200, 2800, 4000):
            K = np.array([[f, 0, 960], [0, f, 540], [0, 0, 1.]])
            R, t, e = ippe(c, K)
            t0 = t[:, 0]; z = R[:, 0, :, 2]
            ctr, n, r, eo, er = circle(t0)
            ang = np.degrees(np.arccos(np.abs(z @ n)))
            print(f"  f={f:5d} reproj px {e[:,0].mean():.3f}/{e[:,1].mean():.3f}  depth {t0[:,2].min():.1f}-{t0[:,2].max():.1f}  radius {r:.2f}  rms out-of-plane {eo:.3f} radial {er:.3f}  normal {n}  marker z vs plane normal: med {np.median(ang):.1f} deg, std {ang.std():.1f}")
