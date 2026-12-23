"""Ultrasound CSV: what is in it, ToF vs distance, and an overview plot."""
import sys, glob, numpy as np, pandas as pd
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
data, out = sys.argv[1], sys.argv[2]; df = pd.read_csv(glob.glob(data + "/*.csv")[0]); e = df.eco_detectado == 1
t = df.t_rel_s.values; d = np.where(e, df.distancia_cm * 10, np.nan)
A = np.polyfit(df.ToF_us[e], df.distancia_cm[e] * 10, 1); r = np.polyval(A, df.ToF_us[e]) - df.distancia_cm[e] * 10
print(f"distance = {A[0]:.5f} mm/us * ToF {A[1]:+.1f} mm  (resid max {abs(r).max():.2f} mm) -> ToF at zero distance {-A[1]/A[0]:.0f} us, speed {2*A[0]*1e3:.1f} m/s if two-way")
print("ToF range", df.ToF_us[e].min(), df.ToF_us[e].max(), "dist mm", np.nanmin(d), np.nanmax(d), "quantisation mm", np.unique(np.round(np.diff(np.unique(d[e])), 2))[:5])
print("missing echo:", (~e).sum(), "of", len(df), "| runs:", np.diff(np.flatnonzero(np.diff(np.r_[0, (~e).astype(int), 0]))).tolist()[::2][:40])
print("t_IMU dt ms", np.diff(df.t_IMU_us).min() / 1e3, np.median(np.diff(df.t_IMU_us)) / 1e3, np.diff(df.t_IMU_us).max() / 1e3, "| t_rel == t_IMU:", np.allclose(t, (df.t_IMU_us - df.t_IMU_us[0]) / 1e6, atol=1e-5))
print("gyro std", df[["gyro_x", "gyro_y", "gyro_z"]].std().round(3).to_dict(), "|accel| mean", np.linalg.norm(df[["accel_x", "accel_y", "accel_z"]], axis=1).mean().round(2), "mag unique rows", len(df[["mag_x", "mag_y", "mag_z"]].drop_duplicates()))
fig, ax = plt.subplots(5, 1, figsize=(15, 14), sharex=True)
ax[0].plot(t, d, ".-", ms=3, lw=.5); [ax[0].axvline(x, c="r", lw=.4, alpha=.5) for x in t[~e]]; ax[0].set_ylabel("distance [mm]"); ax[0].set_title("Ultrasound distance (red lines: no echo detected)")
ax[1].plot(t, np.where(e, df.ToF_us, np.nan), ".-", ms=3, lw=.5); ax[1].set_ylabel("ToF [us]")
ax[2].plot(t, df[["accel_x", "accel_y", "accel_z"]], lw=.8, label=["ax", "ay", "az"]); ax[2].set_ylabel("accel [m/s²]"); ax[2].legend(ncol=3)
ax[3].plot(t, df[["gyro_x", "gyro_y", "gyro_z"]], lw=.8, label=["gx", "gy", "gz"]); ax[3].set_ylabel("gyro [rad/s]"); ax[3].legend(ncol=3)
ax[4].plot(t, df[["mag_x", "mag_y", "mag_z"]], lw=.8, label=["mx", "my", "mz"]); ax[4].plot(t, df.temp_C, "k", lw=.8, label="temp °C"); ax[4].legend(ncol=4); ax[4].set_xlabel("t_rel [s]")
fig.tight_layout(); fig.savefig(out + "/us_overview.png", dpi=100)
