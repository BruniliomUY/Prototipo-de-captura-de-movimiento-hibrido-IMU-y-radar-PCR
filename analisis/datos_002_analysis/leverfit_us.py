"""Ultrasound as a true point-to-point range (master-slave round trip, no offset): reading = k * |p(t) - q|.

p = fixed point of the pendulum box (lever from marker 126, in that marker's frame), q = fixed point of the static box (lever
from marker 87, in frame F). Both levers are fitted. Geometry from video is in length units; k is mm per unit: fixed by a
marker-size assumption, or fitted.  Usage: leverfit_us.py <data dir> <out dir>"""
import sys, glob, numpy as np, pandas as pd
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from scipy.optimize import least_squares
from scene import load, SENSOR_B
C_MM_US = 0.3461      # speed of sound at 25 C (20-30 C gives 0.3432-0.3490, i.e. +-0.8%)
DELAY_US = 20228.1    # responder delay, as implied by the firmware (ToF at which its own distance column is zero)
np.set_printoptions(precision=1, suppress=True, linewidth=200)
data, out = sys.argv[1], sys.argv[2]; S = load(out); B = S["build"](S["small"]); s126 = S["s126"]; SHIFT = -0.02
df = pd.read_csv(glob.glob(data + "/*.csv")[0]); e = df.eco_detectado.values == 1
tu = (df.t_final_us.values - df.t_IMU_us.values[0]) / 1e6 + SHIFT; y = np.where(e, (df.ToF_us.values - DELAY_US) * C_MM_US / 2, np.nan)   # distance from the measured round-trip ToF; the CSV distance column is not used
ok = ~np.isnan(S["th"]); i = np.interp(tu, S["t"][ok], np.flatnonzero(ok), left=np.nan, right=np.nan); has = e & ~np.isnan(i); j = np.round(i[has]).astype(int)
tb, Rb, yy = B["tb"][j], B["Rb"][j], y[has]; th = np.degrees(S["th"][j]); th -= np.median(th)
K = {"7x7 = 15 mm": 15.0 / S["small"], "6x6 = 31 mm": 31.0 / s126}
print(f"video says 7x7 / 6x6 side ratio = {S['small'] / s126:.3f}; 15/31 = {15/31:.3f} -> the two assumed sizes disagree by {100 * (K['6x6 = 31 mm'] / K['7x7 = 15 mm'] - 1):.0f}% in scale")
pb0 = s126 * SENSOR_B; q0 = np.array([-12.0, 21.0, -33.0]) / K["7x7 = 15 mm"]
model = lambda x, k: k * np.linalg.norm(tb + Rb @ x[:3] - x[3:6], axis=1)
def fit(k=None):
    f = (lambda x: model(x, x[6]) - yy) if k is None else (lambda x: model(x, k) - yy)
    s = least_squares(f, np.r_[pb0, q0] if k is not None else np.r_[pb0, q0, 28.0], loss="soft_l1", f_scale=3); k_ = s.x[6] if k is None else k
    sv = np.linalg.svd(s.jac, compute_uv=False)
    return s.x, k_, f(s.x), sv
res = {}
for name, k in list(K.items()) + [("scale fitted", None)]:
    x, k_, r, sv = fit(k); res[name] = (x, k_, r)
    lo, mid, hi = th < np.percentile(th, 12), abs(th) < 25, th > np.percentile(th, 88)
    print(f"{name}: {k_:.2f} mm/unit (6x6 = {k_*s126:.1f} mm, 7x7 = {k_*S['small']:.1f} mm); rms {np.sqrt(np.mean(r**2)):.2f} mm, median |err| {np.median(abs(r)):.2f} mm; mean err dwell-/pass/dwell+ {r[lo].mean():+.1f}/{r[mid].mean():+.1f}/{r[hi].mean():+.1f}")
    print(f"     lever on pendulum (marker-126 frame, x right, y up, z out) {x[:3] * k_} mm  (by eye {pb0 * k_}); lever on static box (F) {x[3:6] * k_} mm (by eye {q0 * k_}); Jacobian singular values {sv.round(1)}")
# with levers fixed by eye
for name, k in K.items(): r = model(np.r_[pb0, q0], k) - yy; print(f"levers by eye, {name}: rms {np.sqrt(np.mean(r**2)):.1f} mm, mean {r.mean():+.1f} mm")
fig, ax = plt.subplots(2, 3, figsize=(19, 9)); t = tu[has]
for c, (name, (x, k_, r)) in enumerate(res.items()):
    a = ax[0, c]; a.plot(t, yy, ".", ms=3, label="ultrasound reading"); a.plot(t, yy + r, "m-", lw=.8, label="k·|p − q|, levers fitted"); a.set_xlim(20, 40); a.set_ylim(130, 215); a.legend(fontsize=8)
    a.set_title(f"{name}: {k_:.1f} mm/unit, rms {np.sqrt(np.mean(r**2)):.2f} mm", fontsize=10); a.set_xlabel("t [s]"); a.set_ylabel("mm")
    a = ax[1, c]; a.scatter(th, r, s=5, c=np.sign(np.gradient(th)), cmap="coolwarm"); a.axhline(0, c="k", lw=.5); a.set_ylim(-15, 15); a.set_xlabel("pendulum angle [deg]"); a.set_ylabel("model − reading [mm]"); a.grid(alpha=.3)
fig.tight_layout(); fig.savefig(out + "/leverfit_us.png", dpi=95)
