import sys, glob, numpy as np, pandas as pd
from pendulum import fit
data, out = sys.argv[1], sys.argv[2]
d = np.load(f"{out}/det_raw_cam1.npz"); sh = np.load(f"{out}/det_cam1.npz")["shift"]
r = fit((d["c6x6"][:, 126] - sh[:, None, :]).astype(float)); th = r["theta"].copy(); th[~(r["err"] < 4)] = np.nan
np.save(out + "/th1_full.npy", th)
df = pd.read_csv(glob.glob(data + "/*.csv")[0]); ti = (df.t_IMU_us.values - df.t_IMU_us.values[0]) / 1e6
t1 = np.arange(len(th)) / 80; ok = ~np.isnan(th); om = np.gradient(th[ok], t1[ok]); res = []
for lag in np.arange(-30, 10, 0.01):
    x = np.interp(ti - lag, t1[ok], om, left=np.nan, right=np.nan); m = ~np.isnan(x)
    if m.sum() < 700: continue
    res.append((lag, np.corrcoef(x[m], df.gyro_z.values[m])[0, 1], m.sum()))
res = np.array(res); pk = [i for i in range(1, len(res) - 1) if res[i, 1] > res[i - 1, 1] and res[i, 1] >= res[i + 1, 1] and res[i, 1] > 0.5]
for i in pk: print(f"lag {res[i,0]:7.2f}  corr {res[i,1]:.3f}  n {int(res[i,2])}")
