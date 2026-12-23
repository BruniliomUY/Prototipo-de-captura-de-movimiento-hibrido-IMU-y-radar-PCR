"""Point-to-point radar model fitted to the continuity track: radar reading = |p(t) - q| - r0.

Same model and three fits as pointfit.py, but the measurement is the Viterbi track of iq_clean.py (one value per frame,
no peak selection and no outlier rejection inside the fit). The track is on the raw range axis; the median offset to the
detector output is added so that the offsets are comparable with pointfit.py.
Usage: pointfit_track.py <data dir> <analysis dir>   (needs iq_clean.npz, radar.npz and the video bundle)
"""
import sys, glob, numpy as np, pandas as pd
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from scipy.optimize import least_squares
from scene import load, MARKER_MM, CYL_RAD

data, out = sys.argv[1], sys.argv[2]; S = load(out); mm = MARKER_MM
df = pd.read_csv(glob.glob(data + "/*.csv")[0]); fi = df.radar_frame.values; rad = np.load(out + "/radar.npz"); trk = np.load(out + "/iq_clean.npz")
tr = rad["epoch"][fi] - df.timestamp.values[0] - 0.030                       # radar frame times on the video clock (as in scene.py)
det = df.distancia_m.values * 1e3; shift = np.nanmedian(det - trk["d_mm"][fi]); y = trk["d_mm"][fi] + shift
peaks = np.full((len(df), max(df.n_picos)), np.nan)
for i, a in enumerate(df.distancias_m): v = [float(s) * 1e3 for s in str(a).split(";")]; peaks[i, :len(v)] = v
ok = ~np.isnan(S["th"])
P = np.stack([np.interp(tr, S["t"][ok], mm * S["radar"][ok, k], left=np.nan, right=np.nan) for k in range(3)], 1)
th = np.interp(tr, S["t"][ok], np.degrees(S["th"][ok]), left=np.nan, right=np.nan)
has = ~np.isnan(P[:, 0]) & ~np.isnan(y) & (np.abs(th - np.nanmedian(th)) < 60)
q_hand = mm * (S["cyl_top"] + S["cyl_bot"]) / 2; q_hand[1] = np.nanmedian(P[:, 1]); r_video = mm * CYL_RAD
dist = lambda q: np.linalg.norm(P - q, axis=1)
fits = {
    "a) q from video, offset fitted": (lambda x: dist(q_hand) - x[0], [r_video], lambda x: (q_hand, x[0])),
    "b) q fitted, offset = video radius": (lambda x: dist(x[:3]) - r_video, q_hand, lambda x: (x[:3], r_video)),
    "c) q and offset fitted": (lambda x: dist(x[:3]) - x[3], np.r_[q_hand, r_video], lambda x: (x[:3], x[3])),
}
print(f"track shifted by {shift:+.1f} mm to the detector's range scale; {has.sum()} frames used (all frames with a video pose)")
print(f"q from video {q_hand.round(1)} mm, radius from video {r_video:.1f} mm; radar point range: min {np.nanmin(P, 0).round(0)} max {np.nanmax(P, 0).round(0)}")
res = {}
for name, (model, x0, split) in fits.items():
    s = least_squares(lambda x: (model(x) - y)[has], x0, loss="soft_l1", f_scale=3); e = (model(s.x) - y)[has]; q, r0 = split(s.x)
    res[name] = (model(s.x), q, r0, np.sqrt(np.mean(e ** 2)))
    mid, lo, hi = np.abs(th - np.nanmedian(th))[has] < 25, th[has] < np.nanpercentile(th, 12), th[has] > np.nanpercentile(th, 88)
    print(f"{name}: q = {np.round(q, 1)} (moved {np.round(q - q_hand, 1)}, |.| = {np.linalg.norm(q - q_hand):.0f} mm), offset {r0:.1f} mm; rms {res[name][3]:.2f} mm, median |err| {np.median(abs(e)):.2f} mm; "
          f"mean model-radar: low-angle dwell {e[lo].mean():+.1f}, pass {e[mid].mean():+.1f}, high-angle dwell {e[hi].mean():+.1f} mm")
print("offset scan (q refitted):")
for r0 in (0, 9.5, 25, 40, 60, 80, 120):
    s = least_squares(lambda x: (dist(x) - r0 - y)[has], res["b) q fitted, offset = video radius"][1], loss="soft_l1", f_scale=3); e = (dist(s.x) - r0 - y)[has]
    print(f"   offset {r0:5.1f} mm: q = {np.round(s.x, 0)}, moved {np.linalg.norm(s.x - q_hand):.0f} mm from the video point, rms {np.sqrt(np.mean(e**2)):.2f} mm")
fig, ax = plt.subplots(2, 3, figsize=(18, 9)); trp = np.repeat(tr[:, None], peaks.shape[1], 1)
for k, (name, (mod, q, r0, rms)) in enumerate(res.items()):
    a = ax[0, k]; a.plot(trp.ravel(), peaks.ravel(), "x", ms=3, c="lightgray", label="detector peaks (CSV)"); a.plot(tr[has], y[has], ".", ms=3, c="C0", label="continuity track"); a.plot(tr, mod, "m-", lw=1, label="|p − q| − offset")
    a.set_xlim(20, 40); a.set_ylim(100, 260); a.set_title(f"{name}\noffset {r0:.0f} mm, q moved {np.linalg.norm(q - q_hand):.0f} mm, rms {rms:.1f} mm", fontsize=10); a.set_xlabel("t [s]"); a.set_ylabel("mm"); a.legend(fontsize=8)
    a = ax[1, k]; a.plot(np.repeat(mod[:, None], peaks.shape[1], 1).ravel(), peaks.ravel(), "x", ms=3, c="lightgray"); a.plot(mod[has], y[has], ".", ms=3, c="C0")
    lim = [np.nanmin(mod), np.nanmax(mod)]; a.plot(lim, lim, "k-"); a.set_ylim(100, 260); a.set_xlabel("model |p − q| − offset [mm]"); a.set_ylabel("continuity track [mm]")
fig.tight_layout(); fig.savefig(out + "/pointfit_track.png", dpi=100)
np.savez(out + "/pointfit_track.npz", tr=tr, y=y, th=th, has=has, det=det, **{f"m{k}": v[0] for k, v in zip("abc", res.values())})   # read by datos_002_analysis/compare.py
