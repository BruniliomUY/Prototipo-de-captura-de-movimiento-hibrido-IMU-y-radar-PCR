"""Load the Acconeer A121 distance-detector recording (.h5) and the students' CSV; plot everything."""
import sys, glob, json, h5py, numpy as np, pandas as pd
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt

def load_h5(path):
    with h5py.File(path, "r") as f:
        cfg = json.loads(f["sessions/session_0/session_config"][()])["groups"][0]["1"]["subsweeps"][0]
        meta = json.loads(f["sessions/session_0/group_0/entry_0/metadata"][()])
        r = f["sessions/session_0/group_0/entry_0/result"]
        fr = r["frame"][()]
        iq = (fr["real"] + 1j * fr["imag"])[:, 0, :]  # (T, n_points)
        out = dict(iq=iq, tick_ms=r["tick"][()], temp=r["temperature"][()],
                   flags={k: r[k][()] for k in ("calibration_needed", "data_saturated", "frame_delayed")},
                   det=json.loads(f["algo/detector_config"][()]), cfg=cfg, meta=meta,
                   start=f["timestamp"][()].decode())
    out["range_m"] = (cfg["start_point"] + cfg["step_length"] * np.arange(cfg["num_points"])) * meta["base_step_length_m"]
    return out

def peak(iq, rng, lo, hi):
    """Strongest peak of |iq| inside [lo, hi] m, parabolic sub-bin interpolation. Returns distance and amplitude."""
    a = np.abs(iq); m = (rng >= lo) & (rng <= hi); i0 = np.flatnonzero(m)[0]
    k = a[:, m].argmax(1) + i0
    k = np.clip(k, 1, a.shape[1] - 2); T = np.arange(len(a))
    y0, y1, y2 = a[T, k - 1], a[T, k], a[T, k + 1]
    d = 0.5 * (y0 - y2) / (y0 - 2 * y1 + y2)
    return rng[k] + d * (rng[1] - rng[0]), y1

if __name__ == "__main__":
    d, out = sys.argv[1], sys.argv[2]
    h = load_h5(glob.glob(d + "/*.h5")[0]); df = pd.read_csv(glob.glob(d + "/*.csv")[0])
    iq, rng, tick = h["iq"], h["range_m"], h["tick_ms"]
    t = (tick - tick[0]) / 1000
    print("h5 start", h["start"], "frames", iq.shape, "range", rng[0], rng[-1], "bin", rng[1] - rng[0])
    print("tick dt ms: unique", np.unique(np.diff(tick), return_counts=True))
    print("flags", {k: int(v.sum()) for k, v in h["flags"].items()}, "temp", np.unique(h["temp"]))
    print("sat |iq| max", np.abs(iq).max(), "int16 clip count", int(((np.abs(iq.real) >= 32767) | (np.abs(iq.imag) >= 32767)).sum()))
    # CSV <-> h5 alignment through radar_frame
    fi = df.radar_frame.values
    print("csv radar_frame", fi.min(), fi.max(), "unique steps", np.unique(np.diff(fi), return_counts=True))
    A = np.polyfit(tick[fi] / 1000, df.timestamp.values, 1)
    resid = df.timestamp.values - np.polyval(A, tick[fi] / 1000)
    print("csv timestamp vs h5 tick: slope", A[0], "resid std ms", resid.std() * 1e3, "min/max ms", resid.min() * 1e3, resid.max() * 1e3)
    print("csv timestamp[0]", pd.to_datetime(df.timestamp.iloc[0], unit="s"), "h5 tick0 epoch", pd.to_datetime(A[1] + A[0] * tick[0] / 1000, unit="s"))
    dp, ap = peak(iq, rng, 0.07, 0.35)
    e = dp[fi] - df.distancia_m.values
    print("own peak - csv distancia: mean %.4f std %.4f median %.4f" % (e.mean(), e.std(), np.median(e)))
    print("csv distancia vs max-intensity peak etc: n_picos", df.n_picos.value_counts().to_dict(), "near_edge", df.near_edge.mean())
    allp = [(ti, float(x), float(s)) for ti, a, b in zip(tick[fi] / 1000 - tick[0] / 1000, df.distancias_m, df.intensidades_db) for x, s in zip(str(a).split(";"), str(b).split(";"))]
    allp = np.array(allp)
    np.savez(out + "/radar.npz", t=t, tick_ms=tick, epoch=np.polyval(A, tick / 1000), range_m=rng, iq=iq, d_peak=dp, a_peak=ap)

    fig, ax = plt.subplots(6, 1, figsize=(15, 19), sharex=True)
    ext = [t[0], t[-1], rng[0], rng[-1]]
    im = ax[0].imshow(20 * np.log10(np.abs(iq.T) + 1), aspect="auto", origin="lower", extent=ext, cmap="viridis")
    ax[0].plot(allp[:, 0], allp[:, 1], ".", ms=1.5, c="w", alpha=.6, label="CSV all peaks")
    ax[0].plot(t[fi], df.distancia_m, "-", lw=.7, c="r", label="CSV distancia_m")
    for y in (h["det"]["start_m"], h["det"]["end_m"]): ax[0].axhline(y, c="w", ls=":", lw=.8)
    ax[0].set_ylabel("range [m]"); ax[0].legend(loc="upper right"); ax[0].set_title("h5 sweep amplitude [dB] (raw range axis) with detector output from CSV")
    fig.colorbar(im, ax=ax[0], pad=.01)
    ax[1].imshow(np.angle(iq.T), aspect="auto", origin="lower", extent=ext, cmap="twilight"); ax[1].set_ylabel("range [m]"); ax[1].set_title("h5 sweep phase")
    ax[2].plot(t[fi], df.distancia_m, lw=.8, label="CSV distancia_m (detector, closest peak)")
    ax[2].plot(t, dp, lw=.8, label="strongest |IQ| peak, raw range axis")
    ax[2].plot(allp[:, 0], allp[:, 1], ".", ms=1.5, c="gray", label="CSV all peaks"); ax[2].set_ylabel("distance [m]"); ax[2].legend(ncol=3)
    ax[3].plot(t[fi], df.intensidad_db, lw=.8, label="CSV intensidad_db"); ax[3].set_ylabel("strength [dB]")
    a3 = ax[3].twinx(); a3.plot(t, 20 * np.log10(ap), c="C1", lw=.8); a3.set_ylabel("peak |IQ| [dB]", color="C1"); ax[3].legend()
    ax[4].plot(t[fi], df[["roll", "pitch", "yaw"]], lw=.8, label=["roll", "pitch", "yaw"])
    ax[4].plot(t[fi], df[["pico_roll", "pico_pitch", "pico_yaw"]], lw=.8, ls="--", label=["pico_roll", "pico_pitch", "pico_yaw"]); ax[4].set_ylabel("deg"); ax[4].legend(ncol=6)
    ax[5].plot(t[fi], df[["accel_x", "accel_y", "accel_z"]], lw=.8, label=["accel_x", "accel_y", "accel_z"])
    ax[5].plot(t[fi], df[["pico_accel_x", "pico_accel_y", "pico_accel_z"]], lw=.8, ls="--", label=["pico_ax", "pico_ay", "pico_az"]); ax[5].set_ylabel("m/s²"); ax[5].legend(ncol=6)
    ax[5].set_xlabel("t since first radar frame [s]")
    fig.tight_layout(); fig.savefig(out + "/radar_overview.png", dpi=110)
