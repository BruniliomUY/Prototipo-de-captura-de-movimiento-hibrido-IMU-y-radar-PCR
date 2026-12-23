"""Ways of matching the video-implied radar->reflector distance to the radar reading."""
import sys, glob, numpy as np, pandas as pd
from scipy.optimize import least_squares
from scene import load, seg_dist, CYL_RAD, MARKER_MM
data, out = sys.argv[1], sys.argv[2]; S = load(out); D = np.load(out + "/scene_dist.npz")
ok = ~np.isnan(S["th"]); tr, dr, m = D["tr"], D["dr"] * 1e3, D["m"]
def video(shift=np.zeros(3)):
    d = seg_dist(S["radar"], S["cyl_top"] + shift, S["cyl_bot"] + shift)[0] - CYL_RAD
    return np.interp(tr, S["t"][ok], d[ok], left=np.nan, right=np.nan)
rms = lambda e: np.sqrt(np.mean(e ** 2))
dv = video()
a, b = np.polyfit(dv[m], dr[m], 1)
print(f"1) gain + additive offset: radar = {a:.1f} mm/side * d {b:+.1f} mm   rms {rms(a*dv[m]+b-dr[m]):.1f} mm  (corr {np.corrcoef(dv[m], dr[m])[0,1]:.3f})")
f = lambda p: p[0] * video(np.array([p[1], 0, 0]))[m] - dr[m]
s = least_squares(f, [30, 0]); print(f"2) gain + reflector shifted along x (boresight): gain {s.x[0]:.1f} mm/side, shift {s.x[1]:+.2f} sides ({s.x[0]*s.x[1]:+.0f} mm)   rms {rms(s.fun):.1f} mm")
f = lambda p: MARKER_MM * video(np.array([p[0], 0, p[1]]))[m] - dr[m]
s3 = least_squares(f, [0, 0]); print(f"3) marker = {MARKER_MM:.0f} mm fixed, reflector shifted in x and z: {s3.x[0]:+.2f}, {s3.x[1]:+.2f} sides ({MARKER_MM*s3.x[0]:+.0f}, {MARKER_MM*s3.x[1]:+.0f} mm)   rms {rms(s3.fun):.1f} mm")
f = lambda p: p[0] * video(np.array([p[1], 0, p[2]]))[m] - dr[m]
s4 = least_squares(f, [30, 0, 0]); print(f"4) gain + shift in x and z: gain {s4.x[0]:.1f} mm/side, shift {s4.x[1]:+.2f}, {s4.x[2]:+.2f} sides   rms {rms(s4.fun):.1f} mm")
np.savez(out + "/fitscale.npz", a=a, b=b, shift3=s3.x, gain2=s.x[0], shift2=s.x[1])
