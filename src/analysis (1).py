"""Fit a 1-DoF model (rigid marker rotating about a fixed axis) to the image corners of the pendulum marker.

Lengths are in units of the marker side. Camera frame: x right, y down, z forward.
Model: corner_k(t) = Rot(n, th_t) (R0 SQ_k + t0 - c) + c, projected with focal f and principal point at the image centre.
"""
import sys, cv2, numpy as np
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix
from fscan import SQ, ippe

W, H = 1920, 1080

def rot(n, th):
    """Rodrigues rotation matrices about unit axis n for angles th (...,) -> (..., 3, 3)."""
    th = np.asarray(th)[..., None, None]
    Kx = np.array([[0, -n[2], n[1]], [n[2], 0, -n[0]], [-n[1], n[0], 0]])
    return np.eye(3) + np.sin(th) * Kx + (1 - np.cos(th)) * (Kx @ Kx)

def corners3d(g, th):
    """g = (n(3), c(3), rvec0(3), t0(3)); th (...,) -> (..., 4, 3) corner positions in the camera frame."""
    n = g[:3] / np.linalg.norm(g[:3]); c = g[3:6]
    X0 = SQ @ cv2.Rodrigues(g[6:9])[0].T + g[9:12]
    return (X0 - c) @ np.swapaxes(rot(n, th), -1, -2) + c

def project(X, f):
    return f * X[..., :2] / X[..., 2:] + [W / 2, H / 2]

def solve_theta(g, f, obs, th0=None, span=np.radians(80), n=321):
    """Per-frame angle minimising reprojection error: grid search (or around th0) then Gauss-Newton."""
    if th0 is None:
        grid = np.linspace(-span, span, n)
        P = project(corners3d(g, grid), f)  # (n,4,2)
        th = np.array([grid[((P - o) ** 2).sum((1, 2)).argmin()] for o in obs])
    else:
        th = th0.copy()
    for _ in range(8):
        e = 1e-5
        r = (project(corners3d(g, th), f) - obs).reshape(len(th), 8)
        J = ((project(corners3d(g, th + e), f) - obs).reshape(len(th), 8) - r) / e
        th = th - (J * r).sum(1) / (J * J).sum(1)
    r = (project(corners3d(g, th), f) - obs).reshape(len(th), 8)
    return th, np.sqrt((r ** 2).mean(1))

def init(obs, f, rng):
    """Initial axis/centre/reference pose from pairs of IPPE solutions; keep the hypothesis with the lowest reprojection error."""
    K = np.array([[f, 0, W / 2], [0, f, H / 2], [0, 0, 1.]])
    R, t, _ = ippe(obs, K)
    x = obs.mean(1)[:, 0]; best = (np.inf, None)
    lo, hi = np.flatnonzero(x < np.percentile(x, 20)), np.flatnonzero(x > np.percentile(x, 80))
    sub = obs[:: max(1, len(obs) // 150)]
    for _ in range(40):
        a, b = rng.choice(lo), rng.choice(hi)
        for i in range(2):
            for j in range(2):
                Rrel = R[b, j] @ R[a, i].T
                rv = cv2.Rodrigues(Rrel)[0].ravel(); ang = np.linalg.norm(rv)
                if ang < 0.3: continue
                c = np.linalg.pinv(np.eye(3) - Rrel) @ (t[b, j] - Rrel @ t[a, i])
                g = np.r_[rv / ang, c, cv2.Rodrigues(R[a, i])[0].ravel(), t[a, i]]
                err = np.median(solve_theta(g, f, sub)[1])
                if err < best[0]: best = (err, g)
    return best

def refine(g, f, obs, th, fit_f):
    """Joint least squares over globals (+ f) and all angles."""
    T = len(obs); ng = 13
    def res(p):
        return (project(corners3d(p[:12], p[ng:]), p[12] if fit_f else f) - obs).ravel()
    S = lil_matrix((8 * T, ng + T), dtype=int)
    S[:, :12] = 1; S[:, 12] = int(fit_f)
    for i in range(T): S[8 * i: 8 * i + 8, ng + i] = 1
    p0 = np.r_[g, f, th]
    sol = least_squares(res, p0, jac_sparsity=S, x_scale="jac", loss="soft_l1", f_scale=1.0, max_nfev=200)
    p = sol.x; p[:3] /= np.linalg.norm(p[:3])
    # gauge: the centre is free along the axis -> take the point of the axis closest to the marker's reference centre
    n, c, t0 = p[:3], p[3:6], p[9:12]; p[3:6] = c + n * ((t0 - c) @ n)
    return p[:12], (p[12] if fit_f else f), p[ng:], np.sqrt((res(sol.x) ** 2).mean())

def fit(obs_all, f0=1400., fit_f=True, seed=0, step=5):
    ok = ~np.isnan(obs_all[:, 0, 0]); idx = np.flatnonzero(ok)
    obs = obs_all[idx].astype(float)
    err0, g = init(obs, f0, np.random.default_rng(seed))
    sub = slice(None, None, step)
    th, _ = solve_theta(g, f0, obs[sub])
    g, f, th, rms = refine(g, f0, obs[sub], th, fit_f)
    th_all, e_all = solve_theta(g, f, obs)
    theta = np.full(len(obs_all), np.nan); err = theta.copy(); theta[idx] = th_all; err[idx] = e_all
    return dict(g=g, f=f, theta=theta, err=err, init_err=err0, rms=rms)

if __name__ == "__main__":
    np.set_printoptions(precision=3, suppress=True, linewidth=200)
    for cam in (1, 2):
        d = np.load(f"{sys.argv[1]}/det_cam{cam}.npz"); obs = d["c6x6"][:, 29]
        for fit_f, f0 in ((False, 1400.), (True, 1400.), (True, 1100.), (True, 1900.)):
            r = fit(obs, f0, fit_f); g = r["g"]
            rad = np.linalg.norm(g[9:12] - g[3:6])
            print(f"cam{cam} fit_f={fit_f} f0={f0:.0f}: init err {r['init_err']:.2f}px -> rms {r['rms']:.3f}px  f={r['f']:.0f}  axis {g[:3]}  centre {g[3:6]}  radius {rad:.2f}  "
                  f"theta range {np.degrees(np.nanmin(r['theta'])):.1f}..{np.degrees(np.nanmax(r['theta'])):.1f} deg  per-frame err med {np.nanmedian(r['err']):.2f} p99 {np.nanpercentile(r['err'], 99):.2f}")
