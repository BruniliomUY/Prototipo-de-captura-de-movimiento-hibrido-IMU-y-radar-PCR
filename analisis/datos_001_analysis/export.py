"""Overlay the fitted pendulum model on sample frames, and write one table at the radar rate with radar, IMU and video quantities."""
import sys, glob, cv2, numpy as np, pandas as pd
from pendulum import corners3d, project
data, out = sys.argv[1], sys.argv[2]
v = np.load(out + "/video.npz"); rad = np.load(out + "/radar.npz"); df = pd.read_csv(glob.glob(data + "/*.csv")[0])
tiles = []
for cam, p in zip((1, 2), sorted(glob.glob(data + "/camara_*.mp4"))):
    g, f = v[f"g{cam}"], float(v[f"f{cam}"]); det = np.load(f"{out}/det_cam{cam}.npz")
    th = np.radians(v[f"th{cam}"]); cap = cv2.VideoCapture(p)
    path = project(corners3d(g, np.linspace(np.nanmin(th), np.nanmax(th), 100)).mean(1), f)
    for fi in (300, 1000, 1150):
        cap.set(cv2.CAP_PROP_POS_FRAMES, fi); im = cap.read()[1]
        cv2.polylines(im, [path.astype(np.int32)], False, (0, 255, 255), 2)
        if not np.isnan(th[fi]):
            cv2.polylines(im, [project(corners3d(g, th[fi]), f).astype(np.int32)], True, (0, 0, 255), 2)
        for dk, ids in (("c6x6", (0, 28, 29)), ("c7x7", (80, 86))):
            for i in ids:
                c = det[dk][fi, i]
                if not np.isnan(c[0, 0]):
                    for q in c: cv2.circle(im, tuple(int(x) for x in q), 5, (0, 255, 0), -1)
                    cv2.putText(im, str(i), tuple(int(x) for x in c.mean(0) + [30, -30]), 0, 1.2, (0, 255, 0), 3)
        cv2.putText(im, f"cam{cam} frame {fi}", (30, 60), 0, 1.6, (0, 255, 255), 3)
        tiles.append(im[100:800, 400:1500] if cam == 1 else im[100:800, 400:1500])
cv2.imwrite(out + "/overlay.jpg", np.vstack([np.hstack(tiles[:3]), np.hstack(tiles[3:])])[::2, ::2], [cv2.IMWRITE_JPEG_QUALITY, 85])

fi = df.radar_frame.values
t = rad["epoch"][fi] - df.timestamp.values[0]
tab = pd.DataFrame(dict(t_s=t, radar_frame=fi, radar_distance_m=df.distancia_m, radar_strength_db=df.intensidad_db, n_peaks=df.n_picos, imu_pitch_deg=df.pitch))
for cam in (1, 2):
    tv = v[f"t{cam}"]
    tab[f"angle_cam{cam}_deg"] = np.interp(t, tv, v[f"ang{cam}"], left=np.nan, right=np.nan)
    for k, ax in enumerate("xyz"):
        tab[f"cam{cam}_{ax}_sides"] = np.interp(t, tv, v[f"P{cam}"][:, k], left=np.nan, right=np.nan)
tab.round(5).to_csv(out + "/radar_video_synced.csv", index=False)
print(tab.describe().T[["count", "min", "max"]])
