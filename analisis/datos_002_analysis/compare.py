"""UWB radar (session 001, continuity track of pointfit_track.py) vs ultrasound (session 002), same analysis."""
import sys, json, numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
d1, d2 = sys.argv[1], sys.argv[2]; U = np.load(d1 + "/pointfit_track.npz"); V = np.load(d2 + "/pointfit_us.npz")
A = dict(name="UWB radar (A121), continuity track", t=U["tr"], y=U["y"], th=U["th"] - np.nanmedian(U["th"]), has=U["has"], mods=[U["ma"], U["mb"], U["mc"]], det=U["det"])
B = dict(name="Ultrasound", t=V["tu"], y=V["y"], th=V["th"], has=V["has"], mods=[V["ma"], V["mb"], V["mb"]], det=None)
def scatter(d, a):
    o = {}; v = ~np.isnan(d) & ~np.isnan(a)
    for nm, m in (("pass", v & (abs(a) < 30)), ("dwell-", v & (a < np.nanpercentile(a, 12))), ("dwell+", v & (a > np.nanpercentile(a, 88)))):
        r = d[m] - (np.polyval(np.polyfit(a[m], d[m], 6), a[m]) if nm == "pass" else np.median(d[m])); o[nm] = (1.4826 * np.median(abs(r - np.median(r))), 100 * np.mean(abs(r) > 6))
    return o
rows = []
for D in (A, B) + ((dict(A, name="UWB radar, detector output (CSV)", y=A["det"]),)):
    h = D["has"] & ~np.isnan(D["y"]); sc = scatter(np.where(h, D["y"], np.nan), D["th"]); r = [np.sqrt(np.mean((m - D["y"])[h] ** 2)) for m in D["mods"]]
    dt = np.median(np.diff(D["t"])); rows.append((D["name"], h.sum(), 1 / dt, np.nanmin(D["y"][h]), np.nanmax(D["y"][h]), *r, *[v for k in ("pass", "dwell-", "dwell+") for v in sc[k]]))
    print(f"{D['name']:36s} n={h.sum():5d} rate {1/dt:.1f} Hz  range {rows[-1][3]:.0f}-{rows[-1][4]:.0f} mm | rms a/b/c {r[0]:.2f}/{r[1]:.2f}/{r[2]:.2f} mm | " + " | ".join(f"{k}: MAD {sc[k][0]:.2f} mm, >6mm {sc[k][1]:.1f}%" for k in sc))
fig, ax = plt.subplots(3, 2, figsize=(16, 14))
for c, D in enumerate((A, B)):
    h = D["has"]; a = ax[0, c]; a.plot(D["t"][h], D["y"][h], ".", ms=3, label="reading"); a.plot(D["t"], D["mods"][1], "m-", lw=.8, label="|p − q| − offset, q fitted (fit b)")
    t0 = np.nanmin(D["t"][h]) + 12; a.set_xlim(t0, t0 + 20); a.set_ylim(110, 225); a.set_title(D["name"]); a.set_xlabel("t [s]"); a.set_ylabel("distance [mm]"); a.legend(fontsize=8); a.grid(alpha=.3)
    a = ax[1, c]; a.plot(D["th"][h], D["y"][h], ".", ms=3); a.set_xlabel("pendulum angle from video [deg] (0 = middle of the swing)"); a.set_ylabel("reading [mm]"); a.set_ylim(110, 225); a.grid(alpha=.3); a.set_title("Reading vs angle")
    a = ax[2, c]; r = (D["mods"][1] - D["y"])[h]; a.scatter(D["th"][h], r, s=5, c=np.sign(np.gradient(D["th"])[h]), cmap="coolwarm"); a.axhline(0, c="k", lw=.5); a.set_ylim(-20, 20)
    a.set_xlabel("pendulum angle [deg]"); a.set_ylabel("fit b model − reading [mm] (colour: swing direction)"); a.set_title(f"Residual of fit b: rms {np.sqrt(np.mean(r**2)):.2f} mm, median |err| {np.median(abs(r)):.2f} mm"); a.grid(alpha=.3)
fig.tight_layout(); fig.savefig(d2 + "/uwb_vs_ultrasound.png", dpi=95)
