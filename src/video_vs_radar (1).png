"""Clean the raw IQ sweeps and select the reflector echo by continuity instead of 'closest CFAR peak'.

Steps: (1) subtract the static complex profile (direct leakage and fixed clutter), (2) coherent Gaussian filter along
range (valid because the phase is almost flat across one pulse), (3) Viterbi ridge track through the amplitude map,
(4) compare with the detector output in the CSV, using the pendulum angle from video as the reference.
Usage: iq_clean.py <data dir> <analysis dir>   (needs radar.npz and echoes.npz in the analysis dir)
"""
import sys, glob, numpy as np, pandas as pd
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from scipy.ndimage import gaussian_filter1d

SIGMA_BINS = 1.5          # range filter width, in 5 mm bins
WIN_MM = (100, 235)       # where the reflector echo can be
PEN, MAXJUMP = 1.0, 4     # Viterbi: dB penalty per (bin jump)^2, largest jump per frame in bins

def clean(iq):
    x = iq - iq.mean(0)
    return gaussian_filter1d(x.real, SIGMA_BINS, axis=1) + 1j * gaussian_filter1d(x.imag, SIGMA_BINS, axis=1)

def viterbi(c):
    """Path through c (T, n) that maximises the summed score minus PEN * jump^2."""
    T, n = c.shape; J = np.arange(n); jump = J[:, None] - J[None, :]
    cost = PEN * jump ** 2.0; cost[abs(jump) > MAXJUMP] = 1e9
    sc = c[0].copy(); bp = np.zeros((T, n), int)
    for i in range(1, T):
        m = sc[None, :] - cost; bp[i] = m.argmax(1); sc = m.max(1) + c[i]
    k = np.zeros(T, int); k[-1] = sc.argmax()
    for i in range(T - 1, 0, -1): k[i - 1] = bp[i, k[i]]
    return k

def track(y, rng):
    a = np.abs(y); w = np.flatnonzero((rng >= WIN_MM[0]) & (rng <= WIN_MM[1])); T = np.arange(len(a))
    k = viterbi(20 * np.log10(a[:, w] + 1)) + w[0]
    y0, y1, y2 = a[T, k - 1], a[T, k], a[T, k + 1]
    return rng[k] + 0.5 * (y0 - y2) / (y0 - 2 * y1 + y2) * (rng[1] - rng[0]), y1

def scatter_stats(d, th):
    """Spread of d around a smooth function of the angle (pass), and around the median at the two dwells."""
    v = ~np.isnan(th) & ~np.isnan(d); out = {}
    for name, m in (("pass", v & (abs(th) < 30)), ("dwell-", v & (th < -33)), ("dwell+", v & (th > 35))):
        res = d[m] - (np.polyval(np.polyfit(th[m], d[m], 6), th[m]) if name == "pass" else np.median(d[m]))
        out[name] = (1.4826 * np.median(abs(res - np.median(res))), 100 * np.mean(abs(res) > 6))
    return out

if __name__ == "__main__":
    data, out = sys.argv[1], sys.argv[2]
    rad = np.load(out + "/radar.npz"); iq, rng, t = rad["iq"], rad["range_m"] * 1e3, rad["t"]
    df = pd.read_csv(glob.glob(data + "/*.csv")[0]); fi = df.radar_frame.values
    th = np.full(len(iq), np.nan); th[fi] = np.load(out + "/echoes.npz")["th"]
    csv = np.full(len(iq), np.nan); csv[fi] = df.distancia_m.values * 1e3
    y = clean(iq); d, amp = track(y, rng)
    off = np.nanmedian(csv - d)   # the detector applies an offset calibration; shift the track for plotting only
    for name, s in (("detector (CSV)", scatter_stats(csv, th)), ("clean + track", scatter_stats(d, th))):
        print(f"{name:15s}", " | ".join(f"{k}: MAD {a:.2f} mm, >6 mm off {b:.1f}%" for k, (a, b) in s.items()))
    print(f"median detector - track offset {off:.1f} mm")
    np.savez(out + "/iq_clean.npz", t=t, d_mm=d, amp=amp, th=th)

    fig = plt.figure(figsize=(16, 17)); gs = fig.add_gridspec(4, 2, height_ratios=[1, 1, .8, 1.1])
    z = (t > 20) & (t < 33); kr = (rng > 80) & (rng < 360); ext = [t[z][0], t[z][-1], rng[kr][0], rng[kr][-1]]
    for row, (img, ttl) in enumerate(((iq, "Raw |IQ| [dB] and detector output"), (y, "Static profile removed, range-filtered |IQ| [dB] and continuity track"))):
        ax = fig.add_subplot(gs[row, :])
        im = ax.imshow(20 * np.log10(abs(img[z][:, kr].T) + 1), aspect="auto", origin="lower", extent=ext, cmap="viridis", vmin=10, vmax=58, interpolation="nearest")
        if row == 0: ax.plot(t[z], csv[z] - off, ".", c="r", ms=4, label="detector (CSV), shifted to the raw range axis")
        else: ax.plot(t[z], d[z], "-", c="r", lw=1, label="continuity track")
        ax.set_ylabel("raw range [mm]"); ax.set_title(ttl); ax.legend(loc="upper right"); fig.colorbar(im, ax=ax, pad=.01)
    ax.set_xlabel("t [s]")
    ax = fig.add_subplot(gs[2, :])
    ax.plot(t, csv - off, ".", ms=2.5, c="C3", label="detector (CSV), shifted"); ax.plot(t, d, "-", lw=.8, c="k", label="continuity track")
    ax.set_ylim(115, 240); ax.set_xlim(t[0], t[-1]); ax.set_xlabel("t [s]"); ax.set_ylabel("raw range [mm]"); ax.legend(ncol=2, loc="upper right"); ax.grid(alpha=.3)
    ax.set_title("Whole recording")
    for col, (dd, ttl) in enumerate(((csv - off, "Detector (CSV) vs pendulum angle"), (d, "Continuity track vs pendulum angle"))):
        ax = fig.add_subplot(gs[3, col]); ax.plot(th, dd, ".", ms=3, c="C3" if col == 0 else "k")
        ax.set_ylim(115, 240); ax.set_xlabel("pendulum angle from video [deg]"); ax.set_ylabel("raw range [mm]"); ax.set_title(ttl); ax.grid(alpha=.3)
    fig.tight_layout(); fig.savefig(out + "/iq_clean.png", dpi=100)
