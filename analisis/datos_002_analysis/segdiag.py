"""Diagnostics for the two-camera pose: does the camera-to-camera frame offset drift, and does each camera roll?"""
import sys, numpy as np, pandas as pd
out = sys.argv[1]; v = np.load(out + "/video.npz")
a1, a2 = (pd.Series(np.degrees(v[k])).interpolate(limit=8).values.copy() for k in ("th1", "th2")); a1 -= np.nanmedian(a1); a2 -= np.nanmedian(a2)
valid = np.flatnonzero(~np.isnan(a2))
for s in np.array_split(valid, 5):
    best = (np.inf, 0)
    for dl in np.arange(120, 127, 0.05):
        x = np.interp(s + dl, np.arange(len(a1)), a1, left=np.nan, right=np.nan); m = ~np.isnan(x) & ~np.isnan(a2[s])
        e = np.sqrt(np.mean((x[m] - a2[s][m] - np.median(x[m] - a2[s][m])) ** 2))
        if e < best[0]: best = (e, dl)
    print(f"cam2 frames {s[0]}-{s[-1]}: best offset {best[1]:.2f} frames (rms {best[0]:.2f} deg)")
for cam, sid in ((1, 87), (2, 42)):
    c = np.load(f"{out}/det_raw_cam{cam}.npz")["c7x7"][:, sid].astype(float); d = c - c.mean(1, keepdims=True)
    ref = np.nanmedian(d, 0); da = np.arctan2(d[..., 1], d[..., 0]) - np.arctan2(ref[:, 1], ref[:, 0]); ang = np.degrees(np.arctan2(np.sin(da), np.cos(da))).mean(1)
    sm = pd.Series(ang).rolling(81, center=True, min_periods=20).median().values
    print(f"cam{cam}: roll of static marker {sid} (1 s median) min {np.nanmin(sm):+.3f} max {np.nanmax(sm):+.3f} deg; per 10 s {np.round([np.nanmedian(sm[k:k+800]) for k in range(0, len(sm), 800)], 3).tolist()}; frame noise {np.nanstd(ang - sm):.3f} deg")
