"""Are there two echoes, or one echo and a model whose minimum sits at the wrong angle? Radar vs angle, radar vs model by swing side."""
import sys, numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from scipy.optimize import least_squares
from scene import load, MARKER_MM, CYL_RAD
out = sys.argv[1]; S = load(out); D = np.load(out + "/scene_dist.npz"); E = np.load(out + "/echoes.npz"); mm = MARKER_MM
ok = ~np.isnan(S["th"]); tr = D["tr"]; th = E["th"]; pk, st = D["peaks"], D["pst"]
P = np.stack([np.interp(tr, S["t"][ok], mm * S["radar"][ok, k], left=np.nan, right=np.nan) for k in range(3)], 1)
q = mm * (S["cyl_top"] + S["cyl_bot"]) / 2; q[1] = np.nanmedian(P[:, 1])
model = np.linalg.norm(P - q, axis=1) - mm * CYL_RAD
# main echo: strongest peak below 185 mm in each frame
cand = np.where((pk < 185) & (st > -40), st, -np.inf); j = cand.argmax(1); main = np.where(np.isfinite(cand.max(1)), pk[np.arange(len(pk)), j], np.nan)
v = ~np.isnan(main) & ~np.isnan(th) & ~np.isnan(model)
i_r, i_m = np.nanargmin(np.where(v, main, np.inf)), np.nanargmin(np.where(v, model, np.inf))
pr = np.polyfit(th[v & (np.abs(th) < 25)], main[v & (np.abs(th) < 25)], 2); pm = np.polyfit(th[v & (np.abs(th) < 25)], model[v & (np.abs(th) < 25)], 2)
print(f"angle of closest approach: radar {-pr[1]/(2*pr[0]):+.1f} deg, video model {-pm[1]/(2*pm[0]):+.1f} deg")
for name, m in (("theta < 0", v & (th < 0)), ("theta > 0", v & (th > 0))):
    a, b = np.polyfit(model[m], main[m], 1); print(f"   {name}: radar = {a:.2f} * model {b:+.0f} mm, rms {np.sqrt(np.mean((a*model[m]+b-main[m])**2)):.1f} mm  (n={m.sum()})")
# shift q along z (the swing direction) so that the model's minimum falls at the radar's angle; fit offset too
f = lambda x: (np.linalg.norm(P - (q + [0, 0, x[0]]), axis=1) - x[1])[v] - main[v]
s = least_squares(f, [0, 10], loss="soft_l1", f_scale=3); print(f"q shifted along z by {s.x[0]:+.1f} mm, offset {s.x[1]:.1f} mm: rms {np.sqrt(np.mean(f(s.x)**2)):.1f} mm")
f3 = lambda x: (np.linalg.norm(P - (q + [x[0], 0, x[1]]), axis=1) - x[2])[v] - main[v]
s3 = least_squares(f3, [0, 0, 10], loss="soft_l1", f_scale=3); print(f"q shifted in x, z by {s3.x[0]:+.1f}, {s3.x[1]:+.1f} mm, offset {s3.x[2]:.1f} mm: rms {np.sqrt(np.mean(f3(s3.x)**2)):.1f} mm")
model2 = np.linalg.norm(P - (q + [0, 0, s.x[0]]), axis=1) - s.x[1]
fig, ax = plt.subplots(1, 3, figsize=(20, 6.5)); o = np.argsort(th)
ax[0].plot(th[v], main[v], ".", ms=3, label="radar main echo"); ax[0].plot(th[o], model[o] + (np.nanmedian(main[v]) - np.nanmedian(model[v])), "k.", ms=1, label="video model (level-shifted)")
ax[0].plot(th[o], model2[o], "m.", ms=1, label=f"model, q moved {s.x[0]:+.0f} mm along z, offset {s.x[1]:.0f} mm")
ax[0].set_xlabel("pendulum angle [deg]"); ax[0].set_ylabel("mm"); ax[0].legend(); ax[0].set_title("Main echo and models vs angle"); ax[0].grid(alpha=.3)
for a, md, ttl in ((ax[1], model, "video model"), (ax[2], model2, "after moving q along z")):
    a.plot(md[v & (th < 0)], main[v & (th < 0)], ".", ms=3, c="C0", label="θ < 0"); a.plot(md[v & (th > 0)], main[v & (th > 0)], ".", ms=3, c="C1", label="θ > 0")
    a.set_xlabel("model [mm]"); a.set_ylabel("radar main echo [mm]"); a.legend(); a.set_title(f"Radar vs model, by side of the swing — {ttl}"); a.grid(alpha=.3)
fig.tight_layout(); fig.savefig(out + "/branches.png", dpi=100)

# --- extended reflector: a flat face normal to x, spanning z1..z2 (tall enough that height does not matter) ---
def plate(x):
    x0, z1, z2 = x; dz = np.maximum(np.maximum(z1 - P[:, 2], P[:, 2] - z2), 0)
    return np.hypot(P[:, 0] - x0, dz)
fp = lambda x: plate(x)[v] - main[v]
sp = least_squares(fp, [60, -90, 0], loss="soft_l1", f_scale=3)
print(f"flat face model: face at x = {sp.x[0]:.0f} mm, spanning z = {sp.x[1]:.0f} .. {sp.x[2]:.0f} mm (width {sp.x[2]-sp.x[1]:.0f} mm): rms {np.sqrt(np.mean(fp(sp.x)**2)):.1f} mm, median |err| {np.median(np.abs(fp(sp.x))):.1f} mm")
print(f"   for reference in F: marker 86 face is z = 0, marker 80 face z = {mm*S['info']['m80_centre_in_F'][2]:.0f} mm; cylinder axis at x = {q[0]:.0f}, z = {q[2]:.0f} mm; radar x = {np.nanmedian(P[:,0]):.0f} mm")
fig, a = plt.subplots(1, 2, figsize=(15, 6))
a[0].plot(th[v], main[v], ".", ms=3, label="radar main echo"); a[0].plot(th[o], plate(sp.x)[o], "r.", ms=1.5, label=f"flat face at x={sp.x[0]:.0f} mm, z={sp.x[1]:.0f}..{sp.x[2]:.0f} mm")
a[0].plot(th[o], model2[o], "m.", ms=1, label="point model (cylinder axis, offset fitted)"); a[0].set_xlabel("pendulum angle [deg]"); a[0].set_ylabel("mm"); a[0].legend(); a[0].grid(alpha=.3); a[0].set_title("Main echo vs angle: point vs flat-face reflector")
pm_ = plate(sp.x); a[1].plot(pm_[v & (th < 0)], main[v & (th < 0)], ".", ms=3, label="θ < 0"); a[1].plot(pm_[v & (th > 0)], main[v & (th > 0)], ".", ms=3, label="θ > 0")
lim = [135, 185]; a[1].plot(lim, lim, "k-"); a[1].set_xlabel("flat-face model [mm]"); a[1].set_ylabel("radar main echo [mm]"); a[1].legend(); a[1].grid(alpha=.3); a[1].set_title("Radar vs flat-face model")
fig.tight_layout(); fig.savefig(out + "/plate_model.png", dpi=100)
