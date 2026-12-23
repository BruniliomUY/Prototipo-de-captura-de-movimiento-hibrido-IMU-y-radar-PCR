"""Point-to-point radar model: radar reading = |p(t) - q| - r0.

p(t): a fixed point of the pendulum body (the radar), q: a fixed point of the static body (centre of the reflector's
circular section), r0: a constant distance offset (reflector radius plus any radar range offset). Coordinates in the static
frame F, mm. All radar peaks above -50 dB are candidates; per frame the peak closest to the model is used and frames whose
best peak is farther than 2 robust sigmas are dropped, iterating until the kept set is stable.
"""
import sys, numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from scipy.optimize import least_squares
from scene import load, MARKER_MM, CYL_RAD

out = sys.argv[1]; S = load(out); D = np.load(out + "/scene_dist.npz"); mm = MARKER_MM
ok = ~np.isnan(S["th"]); tr = D["tr"]
P = np.stack([np.interp(tr, S["t"][ok], mm * S["radar"][ok, k], left=np.nan, right=np.nan) for k in range(3)], 1)   # radar point at radar times
cand = np.where(D["pst"] > -50, D["peaks"], np.nan); has = ~np.isnan(P[:, 0]) & ~np.isnan(cand).all(1)
q_hand = mm * (S["cyl_top"] + S["cyl_bot"]) / 2; r_video = mm * CYL_RAD
q_hand[1] = np.nanmedian(P[:, 1])   # the circle that matters is the section at the radar's height

def robust(model, x0, k=2.0, iters=60):
    x = np.asarray(x0, float); keep_prev = None
    for _ in range(iters):
        r = cand - model(x)[:, None]; r[~has] = np.inf; r = np.where(np.isnan(r), np.inf, r)
        j = np.abs(r).argmin(1); best = r[np.arange(len(r)), j]; y = cand[np.arange(len(r)), j]
        ref = best[has] if keep_prev is None else best[keep_prev]
        if keep_prev is None: ref = ref[np.abs(ref) < 30]
        keep = has & (np.abs(best) < k * 1.4826 * np.median(np.abs(ref - np.median(ref))))
        if keep_prev is not None and (keep == keep_prev).all(): break
        keep_prev = keep
        if len(x): x = least_squares(lambda z: model(z)[keep] - y[keep], x).x
    e = model(x)[keep] - y[keep]
    return x, keep, y, np.sqrt(np.mean(e ** 2))

dist = lambda q: np.linalg.norm(P - q, axis=1)
fits = {
    "a) q from video, offset fitted": (lambda x: dist(q_hand) - x[0], [r_video], lambda x: (q_hand, x[0])),
    "b) q fitted, offset = video radius": (lambda x: dist(x[:3]) - r_video, q_hand, lambda x: (x[:3], r_video)),
    "c) q and offset fitted": (lambda x: dist(x[:3]) - x[3], np.r_[q_hand, r_video], lambda x: (x[:3], x[3])),
}
print(f"radar point range in F [mm]: min {np.nanmin(P, 0).round(0)} max {np.nanmax(P, 0).round(0)}")
print(f"q from video (centre of the cylinder section at radar height) {q_hand.round(1)} mm, radius from video {r_video:.1f} mm")
res = {}
for name, (model, x0, split) in fits.items():
    x, keep, y, rms = robust(model, x0); q, r0 = split(x); res[name] = (model(x), keep, y, q, r0, rms)
    print(f"{name}: q = {np.round(q, 1)} (moved {np.round(q - q_hand, 1)} mm, |.| = {np.linalg.norm(q - q_hand):.0f} mm), offset {r0:.1f} mm; kept {keep.sum()} of {has.sum()} frames, inlier rms {rms:.1f} mm")
# the offset and q are not separately identifiable from a single-axis swing (fit c runs away): scan the offset and refit q
# on the radar peaks selected by fit b, to show the family of equally good solutions
_, kb, yb, qb = res["b) q fitted, offset = video radius"][:4]
print("offset scan (q refitted by least squares on the peaks kept by fit b):")
for r0 in (0, 12.4, 25, 40, 60, 80, 120):
    x = least_squares(lambda x: (dist(x) - r0)[kb] - yb[kb], qb).x; e = (dist(x) - r0)[kb] - yb[kb]
    print(f"   offset {r0:5.1f} mm: q = {np.round(x, 0)}, moved {np.round(x - q_hand, 0)} ({np.linalg.norm(x - q_hand):.0f} mm) from the video point, rms {np.sqrt(np.mean(e**2)):.2f} mm")
ma, ka, ya = res["a) q from video, offset fitted"][:3]; ea = (ma - ya)[ka]; lo = ma[ka] < np.percentile(ma[ka], 20); hi = ma[ka] > np.percentile(ma[ka], 80)
print(f"fit a residual (model - radar): nearest 20% {ea[lo].mean():+.1f} mm, farthest 20% {ea[hi].mean():+.1f} mm")
# q restricted to the cylinder axis line (free height only) plus offset
ax_dir = np.array([0, 1.0, 0])
x, keep, y, rms = robust(lambda x: dist(q_hand + x[0] * ax_dir) - x[1], [0, r_video]); print(f"d) q on the cylinder axis (height free) + offset: height {x[0]:+.0f} mm, offset {x[1]:.1f} mm, kept {keep.sum()}, rms {rms:.1f} mm")
fig, ax = plt.subplots(2, 3, figsize=(18, 9))
for k, (name, (mod, keep, y, q, r0, rms)) in enumerate(res.items()):
    a = ax[0, k]; trp = np.repeat(tr[:, None], cand.shape[1], 1)
    a.plot(trp.ravel(), D["peaks"].ravel(), "x", ms=3, c="lightgray"); a.plot(tr[keep], y[keep], ".", ms=3, c="C0", label="radar peak kept"); a.plot(tr, mod, "m-", lw=1, label="|p − q| − offset")
    a.set_xlim(20, 40); a.set_ylim(100, 260); a.set_title(f"{name}\noffset {r0:.0f} mm, q moved {np.linalg.norm(q - q_hand):.0f} mm, rms {rms:.1f} mm", fontsize=10); a.set_xlabel("t [s]"); a.set_ylabel("mm"); a.legend(fontsize=8)
    a = ax[1, k]; a.plot(np.repeat(mod[:, None], cand.shape[1], 1).ravel(), D["peaks"].ravel(), "x", ms=3, c="lightgray"); a.plot(mod[keep], y[keep], ".", ms=3, c="C0")
    lim = [np.nanmin(mod), np.nanmax(mod)]; a.plot(lim, lim, "k-"); a.set_ylim(100, 260); a.set_xlabel("model |p − q| − offset [mm]"); a.set_ylabel("radar peak [mm]")
fig.tight_layout(); fig.savefig(out + "/pointfit.png", dpi=100)
