"""Compensate slow camera drift: shift every detected corner by minus the (smoothed) image displacement of the static marker.
A small pan/tilt of the phone moves the whole image almost uniformly, so a per-frame translation is enough for a few px of drift.
Also blanks the moving markers outside the analysed window (the part of the video covered by the sensor CSV, plus a margin).
Usage: stabilize.py <out dir>  (reads det_raw_cam*.npz, writes det_cam*.npz)"""
import sys, numpy as np
from scipy.ndimage import median_filter, uniform_filter1d
STATIC = {1: 87, 2: 42}; WINDOW = {1: (1540, 5720), 2: (1417, 5597)}   # frames kept (cam2 = cam1 - 123)
out = sys.argv[1]
for cam in (1, 2):
    d = dict(np.load(f"{out}/det_raw_cam{cam}.npz")); c = d["c7x7"][:, STATIC[cam]].mean(1).astype(float)
    idx = np.arange(len(c)); ok = ~np.isnan(c[:, 0]); c = np.stack([np.interp(idx, idx[ok], c[ok, j]) for j in (0, 1)], 1)
    sm = uniform_filter1d(median_filter(c, size=(41, 1), mode="nearest"), 41, axis=0, mode="nearest")
    lo, hi = WINDOW[cam]; shift = sm - np.median(sm[lo:hi], 0)
    print(f"cam{cam}: drift range in the window x {shift[lo:hi, 0].min():+.1f}..{shift[lo:hi, 0].max():+.1f}, y {shift[lo:hi, 1].min():+.1f}..{shift[lo:hi, 1].max():+.1f} px; residual jitter of the static marker {np.std((c - sm)[lo:hi], 0).round(2)} px")
    for k in ("c6x6", "c7x7"):
        d[k] = (d[k] - shift[:, None, None, :]).astype(np.float32)
        mov = np.nanstd(d[k].mean(2), 0).max(1) > 20          # moving markers
        d[k][:lo, mov] = np.nan; d[k][hi:, mov] = np.nan
    d["shift"] = shift; np.savez_compressed(f"{out}/det_cam{cam}.npz", **d)
