"""Video pendulum angle per camera, sync with the IMU pitch in the CSV, compare with the radar distance."""
import sys, glob, cv2, numpy as np, pandas as pd
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from scipy.optimize import least_squares
from pendulum import fit, corners3d, W, H
from fscan import ippe

np.set_printoptions(precision=3, suppress=True, linewidth=200)
data, out = sys.argv[1], sys.argv[2]
df = pd.read_csv(glob.glob(data + "/*.csv")[0]); rad = np.load(out + "/radar.npz")
t_imu = df.timestamp.values - df.timestamp.values[0]          # s, CSV clock
t_rad = rad["epoch"][df.radar_frame.values] - df.timestamp.values[0]  # radar frame time from sensor ticks, same origin
pitch = df.pitch.values

cams = {}
for cam in (1, 2):
    d = np.load(f"{out}/det_cam{cam}.npz")
    r = fit(d["c6x6"][:, 29]); t = d["pts_ms"] / 1000
    th = np.degrees(r["theta"]); bad = ~(r["err"] < 3); th[bad] = np.nan
    print(f"cam{cam}: f={r['f']:.0f} rms={r['rms']:.2f}px bad frames {bad.sum()}")
    th = pd.Series(th).interpolate(limit=8).values
    # sync: pitch(t_imu) ~ a * theta(t_imu - lag) + b
    def model(lag):
        x = np.interp(t_imu - lag, t, th, left=np.nan, right=np.nan); m = ~np.isnan(x)
        A = np.c_[x[m], np.ones(m.sum())]; co = np.linalg.lstsq(A, pitch[m], rcond=None)[0]
        return np.sqrt(((A @ co - pitch[m]) ** 2).mean()), co, m.sum()
    lags = np.arange(-5, 15, 0.02); e = np.array([model(l)[0] if model(l)[2] > 600 else np.nan for l in lags])
    l0 = lags[np.nanargmin(e)]; fine = np.arange(l0 - 0.05, l0 + 0.05, 0.001); l1 = fine[np.argmin([model(l)[0] for l in fine])]
    rms, co, n = model(l1)
    print(f"   lag video->csv {l1:.3f} s  pitch = {co[0]:.3f} * theta + {co[1]:.1f}  rms {rms:.2f} deg  n={n}")
    cams[cam] = dict(r=r, t=t + l1, th=th, ang=co[0] * th + co[1], lag=l1, co=co, d=d)

# ---- fixed markers and geometry (units: side of marker 29, assuming marker 0 has the same side)
def static_pose(c, f):
    c = c[~np.isnan(c[:, 0, 0])]; med = np.median(c, 0); c = c[np.abs(c - med).max((1, 2)) < 3]; med = np.median(c, 0)
    K = np.array([[f, 0, W / 2], [0, f, H / 2], [0, 0, 1.]])
    R, t, e = ippe(med[None], K)
    return R[0], t[0], e[0], len(c)
for cam, fid in ((1, 86), (2, 80)):
    c = cams[cam]; g, f = c["r"]["g"], c["r"]["f"]
    n = g[:3]; ctr = g[3:6]
    R0, t0, e0, n0 = static_pose(c["d"]["c6x6"][:, 0], f)
    Rs, ts, es, ns = static_pose(c["d"]["c7x7"][:, fid], f)
    print(f"cam{cam}: marker 0 n={n0} reproj {e0}  t {t0[0]}  normal {R0[0][:, 2]} alt normal {R0[1][:, 2]}")
    print(f"        marker {fid} n={ns} reproj {es} t(own units) {ts[0]} normal {Rs[0][:, 2]} alt {Rs[1][:, 2]}")
    # size ratio of the small marker making it coplanar with marker 0
    nz = R0[0][:, 2]; ratio = (t0[0] @ nz) / (ts[0] @ nz)
    print(f"        small/large side ratio if coplanar: {ratio:.3f}; centre distance 0->{fid}: {np.linalg.norm(ratio * ts[0] - t0[0]):.2f} sides")
    print(f"        swing axis vs marker-0 normal: {np.degrees(np.arccos(abs(n @ nz))):.1f} deg; axis-to-marker0 distance {np.linalg.norm(np.cross(t0[0] - ctr, n)):.2f}; marker0 offset along axis {((t0[0] - ctr) @ n):.2f}")
    # pendulum marker centre and pose in the marker-0 frame for every frame
    thr = c["r"]["theta"]; X = corners3d(g, thr)  # (T,4,3)
    P = (X.mean(1) - t0[0]) @ R0[0]  # coordinates in marker-0 frame (x right, y up, z out of the marker)
    c.update(P=P, dist=np.linalg.norm(P, axis=1), R0=R0[0], t0=t0[0])
    print(f"        pendulum marker centre in marker-0 frame: min {np.nanmin(P, 0)} max {np.nanmax(P, 0)}; centre distance range {np.nanmin(c['dist']):.2f}-{np.nanmax(c['dist']):.2f} sides")

c1, c2 = cams[1], cams[2]
print("cam1 vs cam2 angle (common time): ", end="")
tt = np.arange(max(c1["t"][0], c2["t"][0]), min(c1["t"][-1], c2["t"][-1]), 1 / 80)
a1, a2 = np.interp(tt, c1["t"], c1["ang"]), np.interp(tt, c2["t"], c2["ang"])
print(f"rms diff {np.sqrt(np.nanmean((a1 - a2) ** 2)):.2f} deg, cam offset {c1['lag'] - c2['lag']:.3f} s")
np.savez(out + "/video.npz", **{f"{k}{cam}": cams[cam][k] for cam in cams for k in ("t", "th", "ang", "P", "dist")},
         **{f"g{cam}": cams[cam]["r"]["g"] for cam in cams}, **{f"f{cam}": cams[cam]["r"]["f"] for cam in cams})

# ---- radar distance vs pendulum angle
ang_fun = lambda tq: np.nanmean([np.interp(tq, c["t"], c["ang"], left=np.nan, right=np.nan) for c in cams.values()], 0)
dr = df.distancia_m.values; st = df.intensidad_db.values
def geo(p, a):  # distance between a point on the pendulum and a fixed point, minus a constant (reflector radius / offsets)
    return np.sqrt(np.maximum(p[0] + p[1] * np.cos(np.radians(a - p[2])), 1e-9)) - p[3]
def resid(p, m):
    return geo(p[:4], ang_fun(t_rad + p[4])[m]) - dr[m]
a0 = ang_fun(t_rad); valid = ~np.isnan(a0) & (st > -32)
sol = least_squares(resid, [0.3 ** 2 + 0.25 ** 2, -2 * .3 * .25, 0, 0.0, 0.0], args=(valid,), loss="soft_l1", f_scale=0.003)
p = sol.x; a = ang_fun(t_rad + p[4]); res = geo(p[:4], a) - dr
print(f"radar fit: A={p[0]:.4f} B={p[1]:.4f} phi={p[2]:.2f} deg offset={p[3]:.4f} m  radar time shift {p[4]*1e3:.0f} ms")
print(f"   n valid {valid.sum()} / {len(dr)}; residual rms {np.sqrt(np.nanmean(res[valid]**2))*1e3:.2f} mm, MAD-sigma {1.4826*np.nanmedian(np.abs(res[valid]-np.nanmedian(res[valid])))*1e3:.2f} mm")
vel = np.gradient(a, t_rad)

fig, ax = plt.subplots(4, 1, figsize=(15, 15))
ax[0].plot(t_imu, pitch, "k.-", ms=2, lw=.6, label="IMU pitch (CSV)")
for cam, c in cams.items(): ax[0].plot(c["t"], c["ang"], lw=.9, label=f"video cam{cam} (lag {c['lag']:.2f} s, pitch = {c['co'][0]:.2f}·θ {c['co'][1]:+.1f})")
ax[0].set_ylabel("pendulum angle [deg]"); ax[0].legend(ncol=3); ax[0].set_title("Sync: pendulum angle from video vs IMU pitch")
ax[1].plot(t_rad, dr, ".", ms=2, c="gray", label="radar distancia_m (all)")
ax[1].plot(t_rad[valid], dr[valid], ".", ms=3, c="C0", label="radar, strength > -32 dB")
ax[1].plot(t_rad, geo(p[:4], a), "r-", lw=.8, label="rigid-geometry model driven by video angle")
ax[1].set_ylabel("distance [m]"); ax[1].set_xlabel("t [s] (CSV clock)"); ax[1].legend(ncol=3); ax[1].set_ylim(0.1, 0.26)
for a_ in ax[:2]: a_.set_xlim(0, t_imu[-1])
sc = ax[2].scatter(a, dr, c=st, s=5, cmap="viridis"); fig.colorbar(sc, ax=ax[2], label="strength [dB]", pad=.01)
aa = np.linspace(np.nanmin(a), np.nanmax(a), 300); ax[2].plot(aa, geo(p[:4], aa), "r-", lw=1, label="model fit")
ax[2].set_xlabel("pendulum angle from video [deg]"); ax[2].set_ylabel("radar distance [m]"); ax[2].legend()
ax[3].scatter(a[valid], res[valid] * 1e3, c=np.sign(vel[valid]), s=5, cmap="coolwarm"); ax[3].axhline(0, c="k", lw=.5)
ax[3].set_xlabel("pendulum angle from video [deg]"); ax[3].set_ylabel("model − radar [mm] (colour: swing direction)"); ax[3].set_ylim(-15, 15)
fig.tight_layout(); fig.savefig(out + "/video_vs_radar.png", dpi=110)
