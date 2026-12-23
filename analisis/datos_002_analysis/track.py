"""Per-camera fixed-axis fit of the pendulum marker, camera-to-camera frame offset, and video-to-CSV lag from the gyro.
Usage: track.py <data dir> <out dir>. Writes video.npz (th1, th2 [rad], g1, g2, f1, f2, delta, lag1)."""
import sys, glob, numpy as np, pandas as pd
from pendulum import fit
PEND = ("c6x6", 126)
data, out = sys.argv[1], sys.argv[2]; res = {}
for cam in (1, 2):
    d = np.load(f"{out}/det_cam{cam}.npz"); r = fit(d[PEND[0]][:, PEND[1]])
    th = r["theta"].copy(); bad = ~(r["err"] < 3); th[bad] = np.nan
    print(f"cam{cam}: f={r['f']:.0f} rms={r['rms']:.2f}px, frames {len(th)}, detected {np.sum(~np.isnan(r['theta']))}, bad fit {int(bad.sum() - np.isnan(r['theta']).sum())}, theta {np.degrees(np.nanmin(th)):.1f}..{np.degrees(np.nanmax(th)):.1f} deg, radius {np.linalg.norm(r['g'][9:12]-r['g'][3:6]):.2f}")
    res[f"th{cam}"] = th; res[f"g{cam}"] = r["g"]; res[f"f{cam}"] = r["f"]
a1, a2 = (pd.Series(np.degrees(res[k])).interpolate(limit=8).values for k in ("th1", "th2"))
a1 = a1 - np.nanmedian(a1); a2 = a2 - np.nanmedian(a2); best = (np.inf, 0, 1)
for sgn in (1, -1):
    for dl in np.arange(-200, 200, 0.25):
        x = np.interp(np.arange(len(a2)) + dl, np.arange(len(a1)), a1, left=np.nan, right=np.nan); m = ~np.isnan(x) & ~np.isnan(a2)
        if m.sum() < 1500: continue
        e = np.sqrt(np.mean((x[m] - sgn * a2[m] - np.median(x[m] - sgn * a2[m])) ** 2))
        if e < best[0]: best = (e, dl, sgn)
print(f"cam2 frame j <-> cam1 frame j + {best[1]:.2f} (sign {best[2]}), angle rms {best[0]:.2f} deg")
df = pd.read_csv(glob.glob(data + "/*.csv")[0]); ti = (df.t_IMU_us.values - df.t_IMU_us.values[0]) / 1e6
t1 = np.arange(len(a1)) / 80; ok = ~np.isnan(a1); om = np.gradient(np.radians(a1[ok]), t1[ok]); lb = None
for ax in ("gyro_x", "gyro_y", "gyro_z"):
    for lag in np.arange(-22, -18, 0.01):  # periodic ambiguity resolved with the full video (lagcheck.py)
        x = np.interp(ti - lag, t1[ok], om, left=np.nan, right=np.nan); m = ~np.isnan(x)
        if m.sum() < 900: continue
        c = np.corrcoef(x[m], df[ax].values[m])[0, 1]
        if lb is None or abs(c) > abs(lb[0]): lb = (c, lag, ax, np.polyfit(x[m], df[ax].values[m], 1)[0], m.sum())
print(f"video cam1 frame 0 is at CSV t = {lb[1]:.2f} s (cam1 time = CSV time - lag); {lb[2]} = {lb[3]:.3f} * dtheta/dt, corr {lb[0]:.3f}, n={lb[4]}")
np.savez(out + "/video.npz", delta=best[1], lag1=lb[1], **res)
