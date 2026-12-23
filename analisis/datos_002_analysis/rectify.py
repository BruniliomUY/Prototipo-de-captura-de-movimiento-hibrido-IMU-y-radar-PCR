"""Rectify the pendulum box face with marker 126 (grid in marker sides), and crop the static box, to pick points by eye."""
import sys, glob, cv2, numpy as np
data, out = sys.argv[1], sys.argv[2]; vids = sorted(glob.glob(data + "/camara_*.mp4")); S = 200; tiles = []; crops = []
for cam in (1, 2):
    det = np.load(f"{out}/det_cam{cam}.npz"); c126 = det["c6x6"][:, 126]; x = c126.mean(1)[:, 0]
    side = np.linalg.norm(c126 - np.roll(c126, 1, 1), axis=2).mean(1)
    for fi in (int(np.nanargmax(side)), int(np.nanargmin(np.abs(x - np.nanmedian(x))))):
        cap = cv2.VideoCapture(vids[cam - 1]); cap.set(cv2.CAP_PROP_POS_FRAMES, fi); im = cap.read()[1]; c = c126[fi]
        xr, yr = (-1.5, 1.5), (-1.0, 3.0)
        dst = np.float32([[(u - xr[0]) * S, (yr[1] - v) * S] for u, v in ((-.5, .5), (.5, .5), (.5, -.5), (-.5, -.5))])
        w = cv2.warpPerspective(im, cv2.getPerspectiveTransform(c.astype(np.float32), dst), (int(3 * S), int(4 * S)), flags=cv2.INTER_CUBIC)
        for u in np.arange(-1.5, 1.51, 0.25):
            cv2.line(w, (int((u - xr[0]) * S), 0), (int((u - xr[0]) * S), w.shape[0]), (0, 255, 255) if abs(u * 2 - round(u * 2)) < 1e-6 else (120, 120, 120), 1)
            if abs(u * 2 - round(u * 2)) < 1e-6: cv2.putText(w, f"{u:g}", (int((u - xr[0]) * S) + 2, 15), 0, 0.5, (0, 255, 255), 1)
        for v in np.arange(-1, 3.01, 0.25):
            cv2.line(w, (0, int((yr[1] - v) * S)), (w.shape[1], int((yr[1] - v) * S)), (0, 255, 255) if abs(v * 2 - round(v * 2)) < 1e-6 else (120, 120, 120), 1)
            if abs(v * 2 - round(v * 2)) < 1e-6: cv2.putText(w, f"{v:g}", (2, int((yr[1] - v) * S) - 3), 0, 0.5, (0, 255, 255), 1)
        cv2.putText(w, f"cam{cam} f{fi}", (10, w.shape[0] - 10), 0, 0.8, (0, 0, 255), 2); tiles.append(w)
    key = 87 if cam == 1 else 42; cs = np.nanmedian(det["c7x7"][:, key], 0).mean(0); fi = int(np.nanargmax(np.abs(x - cs[0])))
    cap = cv2.VideoCapture(vids[cam - 1]); cap.set(cv2.CAP_PROP_POS_FRAMES, fi); im = cap.read()[1]
    x0, y0 = int(np.clip(cs[0] - 330, 0, 1920 - 660)), int(np.clip(cs[1] - 420, 0, 1080 - 760)); k = 2
    cr = cv2.resize(im[y0:y0 + 760, x0:x0 + 660], None, fx=k, fy=k, interpolation=cv2.INTER_CUBIC)
    for xx in range(x0 - x0 % 50 + 50, x0 + 660, 50): cv2.line(cr, ((xx - x0) * k, 0), ((xx - x0) * k, 760 * k), (0, 255, 255), 1); cv2.putText(cr, str(xx), ((xx - x0) * k + 2, 14), 0, 0.5, (0, 255, 255), 1)
    for yy in range(y0 - y0 % 50 + 50, y0 + 760, 50): cv2.line(cr, (0, (yy - y0) * k), (660 * k, (yy - y0) * k), (0, 255, 255), 1); cv2.putText(cr, str(yy), (2, (yy - y0) * k - 2), 0, 0.5, (0, 255, 255), 1)
    for dk, ids in (("c6x6", (126,)), ("c7x7", (0, 28, 36, 42, 87))):
        for i in ids:
            q = det[dk][:, i]; q = q[fi] if not np.isnan(q[fi, 0, 0]) else np.nanmedian(q, 0)
            if not np.isnan(q[0, 0]): cv2.putText(cr, str(i), tuple(int(z) for z in (q.mean(0) - [x0, y0]) * k + [40, -40]), 0, 1.0, (0, 255, 0), 2)
    cv2.putText(cr, f"cam{cam} f{fi}", (10, 760 * k - 10), 0, 0.9, (0, 0, 255), 2); crops.append(cr)
cv2.imwrite(out + "/rect.jpg", np.hstack(tiles), [cv2.IMWRITE_JPEG_QUALITY, 88]); cv2.imwrite(out + "/static_crop.jpg", np.hstack(crops), [cv2.IMWRITE_JPEG_QUALITY, 85])
