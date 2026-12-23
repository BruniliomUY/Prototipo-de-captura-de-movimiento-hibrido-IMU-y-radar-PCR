"""Point-to-point model for the ultrasound ranger: reading = |p(t) - q| - r0, with no offset (master-slave round trip),
for the two points placed by eye and with the static-box point fitted. No peak selection or outlier rejection: every reading with an
echo and a video pose is used. Coordinates in the static frame F, mm.
Usage: pointfit_us.py <data dir> <out dir>"""
import sys, glob, json, numpy as np, pandas as pd
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from scipy.optimize import least_squares
from scene import load

C_MM_US = 0.3461      # speed of sound at 25 C (20-30 C gives 0.3432-0.3490, i.e. +-0.8%)
DELAY_US = 20228.1    # responder delay, as implied by the firmware (ToF at which its own distance column is zero)
Q_HAND = np.array([-12.0, np.nan, -33.0])   # centre of the static box's side face that looks at the pendulum (by eye: box ~31 mm wide, ~66 mm deep); y set to the sensor height
data, out = sys.argv[1], sys.argv[2]; S = load(out); mm = S["mm"]; B = S["build"](S["small"])
df = pd.read_csv(glob.glob(data + "/*.csv")[0]); e = df.eco_detectado.values == 1
tu = (df.t_final_us.values - df.t_IMU_us.values[0]) / 1e6; tu[~e] = (df.t_IMU_us.values[~e] - df.t_IMU_us.values[0]) / 1e6 - 0.01295
y = np.where(e, (df.ToF_us.values - DELAY_US) * C_MM_US / 2, np.nan); ok = ~np.isnan(S["th"]); th0 = np.degrees(S["th"]) - np.degrees(np.nanmedian(S["th"][ok]))
def at(shift):
    P = np.stack([np.interp(tu + shift, S["t"][ok], mm * B["sensor"][ok, k], left=np.nan, right=np.nan) for k in range(3)], 1)
    return P, np.interp(tu + shift, S["t"][ok], th0[ok], left=np.nan, right=np.nan)
P, th = at(0.0); q_hand = Q_HAND.copy(); q_hand[1] = np.nanmedian(P[:, 1])
# time shift between ultrasound and video: scan with the most flexible point model
def cost(shift):
    P_, _ = at(shift); h = ~np.isnan(P_[:, 0]) & e
    s = least_squares(lambda x: (np.linalg.norm(P_ - x, axis=1) - y)[h], q_hand, loss="soft_l1", f_scale=3); return np.sqrt(np.mean((np.linalg.norm(P_ - s.x, axis=1) - y)[h] ** 2))
shifts = np.arange(-0.12, 0.121, 0.01); cs = [cost(s) for s in shifts]; shift = float(shifts[int(np.argmin(cs))])
print("time-shift scan (s: rms mm):", " ".join(f"{s:+.2f}:{c:.2f}" for s, c in zip(shifts[::2], cs[::2])), f"-> using {shift:+.2f} s")
for nm, sel in (("first half", tu < np.nanmedian(tu)), ("second half", tu >= np.nanmedian(tu))):
    def c2(sh):
        P_, _ = at(sh); h = ~np.isnan(P_[:, 0]) & e & sel; return np.sqrt(np.mean(least_squares(lambda x: (np.linalg.norm(P_ - x, axis=1) - y)[h], q_hand, loss="soft_l1", f_scale=3).fun ** 2))
    cc = [c2(sh) for sh in shifts]; print(f"   best time shift, {nm}: {shifts[int(np.argmin(cc))]:+.2f} s")
P, th = at(shift); has = ~np.isnan(P[:, 0]) & e; dist = lambda q: np.linalg.norm(P - q, axis=1)
print(f"{has.sum()} readings used of {len(df)} rows ({(~e).sum()} without echo); sensor point range min {np.nanmin(P, 0).round(0)} max {np.nanmax(P, 0).round(0)}; q by eye {q_hand.round(1)}")
fits = {
    "a) both points by eye (no fit)": (lambda x: dist(q_hand), [], lambda x: (q_hand, 0.0)),
    "b) static-box point fitted": (lambda x: dist(x[:3]), q_hand, lambda x: (x[:3], 0.0)),
}
res = {}; summ = {}
for name, (model, x0, split) in fits.items():
    sx = least_squares(lambda x: (model(x) - y)[has], x0, loss="soft_l1", f_scale=3).x if len(x0) else np.array([]); s = type('S', (), dict(x=sx)); r = (model(s.x) - y)[has]; q, r0 = split(s.x)
    mid, lo, hi = np.abs(th[has]) < 25, th[has] < np.nanpercentile(th, 12), th[has] > np.nanpercentile(th, 88)
    res[name] = (model(s.x), q, r0, np.sqrt(np.mean(r ** 2)), s.x); summ[name] = dict(rms=float(np.sqrt(np.mean(r ** 2))), med=float(np.median(abs(r))), offset=float(r0))
    print(f"{name}: x = {np.round(s.x, 1)}; q moved {np.linalg.norm(np.nan_to_num(q - q_hand)):.0f} mm, rms {summ[name]['rms']:.2f} mm, median |err| {summ[name]['med']:.2f} mm; "
          f"mean model-reading: low-angle dwell {r[lo].mean():+.1f}, pass {r[mid].mean():+.1f}, high-angle dwell {r[hi].mean():+.1f} mm")
# repeatability of the reading itself (no geometry): spread around a smooth function of the angle, as in iq_clean.scatter_stats
def scatter(d, a):
    o = {}; v = ~np.isnan(d) & ~np.isnan(a)
    for nm, m in (("pass", v & (abs(a) < 30)), ("dwell-", v & (a < np.nanpercentile(a, 12))), ("dwell+", v & (a > np.nanpercentile(a, 88)))):
        r = d[m] - (np.polyval(np.polyfit(a[m], d[m], 6), a[m]) if nm == "pass" else np.median(d[m])); o[nm] = (float(1.4826 * np.median(abs(r - np.median(r)))), float(100 * np.mean(abs(r) > 6)))
    return o
sc = scatter(y, th); print("reading repeatability:", " | ".join(f"{k}: MAD {a:.2f} mm, >6 mm off {b:.1f}%" for k, (a, b) in sc.items()))
json.dump(dict(fits=summ, scatter=sc, n=int(has.sum()), rows=int(len(df)), no_echo=int((~e).sum()), shift=shift, range=[float(np.nanmin(y)), float(np.nanmax(y))]), open(out + "/pointfit_us.json", "w"))
np.savez(out + "/pointfit_us.npz", tu=tu + shift, y=y, th=th, has=has, P=P, **{f"m{k}": v[0] for k, v in zip("ab", res.values())}, qb=res["b) static-box point fitted"][1], q_hand=q_hand)
fig, ax = plt.subplots(2, 2, figsize=(13, 9))
for k, (name, (mod, q, r0, rms, _)) in enumerate(res.items()):
    a = ax[0, k]; a.plot(tu[has] + shift, y[has], ".", ms=3, c="C0", label="ultrasound reading"); a.plot(tu + shift, mod, "m-", lw=1, label="model")
    a.set_xlim(20, 40); a.set_ylim(120, 225); a.set_title(f"{name}: rms {rms:.1f} mm", fontsize=10); a.set_xlabel("t [s]"); a.set_ylabel("mm"); a.legend(fontsize=8)
    a = ax[1, k]; a.scatter(mod[has], y[has], s=4, c=np.sign(th[has]), cmap="coolwarm"); lim = [np.nanmin(mod), np.nanmax(mod)]; a.plot(lim, lim, "k-"); a.set_ylim(120, 225); a.set_xlabel("model [mm]"); a.set_ylabel("ultrasound reading [mm] (colour: side of the swing)")
fig.tight_layout(); fig.savefig(out + "/pointfit_us.png", dpi=95)
