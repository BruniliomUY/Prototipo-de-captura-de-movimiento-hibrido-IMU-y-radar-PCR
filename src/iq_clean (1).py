"""Radar echoes as a function of the pendulum angle: all detector peaks, and the raw range profile from the h5 averaged per angle."""
import sys, glob, numpy as np, pandas as pd
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from scene import load, MARKER_MM
data, out = sys.argv[1], sys.argv[2]; S = load(out); D = np.load(out + "/scene_dist.npz"); rad = np.load(out + "/radar.npz")
df = pd.read_csv(glob.glob(data + "/*.csv")[0]); fi = df.radar_frame.values
ok = ~np.isnan(S["th"]); tr = D["tr"]; th = np.interp(tr, S["t"][ok], np.degrees(S["th"][ok]), left=np.nan, right=np.nan)
th = th - np.nanmedian(th[np.abs(df.pitch.values) < 2])           # 0 = pendulum hanging (IMU pitch 0)
th[np.abs(th) > 60] = np.nan   # a few frames with a spurious angle
vel = np.gradient(th, tr); pk, st = D["peaks"], D["pst"]
fig, ax = plt.subplots(1, 3, figsize=(21, 8))
T = np.repeat(th[:, None], pk.shape[1], 1)
sc = ax[0].scatter(T.ravel(), pk.ravel(), c=st.ravel(), s=5, cmap="viridis", vmin=-55, vmax=-22); fig.colorbar(sc, ax=ax[0], label="strength [dB]")
ax[0].set_xlabel("pendulum angle [deg]"); ax[0].set_ylabel("radar peak distance [mm]"); ax[0].set_title("All detector peaks vs angle"); ax[0].set_ylim(100, 360); ax[0].grid(alpha=.3)
first = np.isclose(pk, df.distancia_m.values[:, None] * 1e3)
ax[1].plot(T[~first], pk[~first], ".", ms=3, c="lightgray", label="other peaks"); ax[1].plot(th, df.distancia_m * 1e3, ".", ms=3, c="C3", label="detector output (closest peak)")
ax[1].set_xlabel("pendulum angle [deg]"); ax[1].set_ylim(100, 240); ax[1].grid(alpha=.3); ax[1].legend(); ax[1].set_title("Detector output vs other peaks")
# raw profile per angle
iq = np.abs(rad["iq"][fi]); rng = rad["range_m"] * 1e3; bins = np.arange(np.floor(np.nanmin(th)), np.ceil(np.nanmax(th)) + 1, 1.0)
img = np.full((len(rng), len(bins) - 1), np.nan)
for k in range(len(bins) - 1):
    m = (th >= bins[k]) & (th < bins[k + 1])
    if m.sum(): img[:, k] = 20 * np.log10(iq[m].mean(0) + 1)
keep = rng > 80
im = ax[2].imshow(img[keep], origin="lower", aspect="auto", extent=[bins[0], bins[-1], rng[keep][0], rng[keep][-1]], cmap="magma"); fig.colorbar(im, ax=ax[2], label="mean |IQ| [dB]")
ax[2].set_xlabel("pendulum angle [deg]"); ax[2].set_ylabel("raw range axis [mm]"); ax[2].set_title("h5 range profile averaged per angle (raw range, not offset-calibrated)")
fig.tight_layout(); fig.savefig(out + "/echoes.png", dpi=100)
np.savez(out + "/echoes.npz", th=th, vel=vel)
