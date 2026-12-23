"""Rectify the pendulum box face using marker 29 (marker plane), with a grid in marker-side units, to read off the radar position."""
import sys, glob, cv2, numpy as np
data, out = sys.argv[1], sys.argv[2]
vids = sorted(glob.glob(data + "/camara_*.mp4")); S = 220
tiles = []
for cam, fi in ((1, 1494), (2, 1416), (1, 1700), (2, 1622)):
    det = np.load(f"{out}/det_cam{cam}.npz"); c = det["c6x6"][fi, 29]
    cap = cv2.VideoCapture(vids[cam - 1]); cap.set(cv2.CAP_PROP_POS_FRAMES, fi); im = cap.read()[1]
    xr, yr = (-1.5, 1.5), (-1.0, 3.0)  # marker units, y up
    dst = np.float32([[(x - xr[0]) * S, (yr[1] - y) * S] for x, y in ((-.5, .5), (.5, .5), (.5, -.5), (-.5, -.5))])
    Hm = cv2.getPerspectiveTransform(c.astype(np.float32), dst)
    w = cv2.warpPerspective(im, Hm, (int((xr[1] - xr[0]) * S), int((yr[1] - yr[0]) * S)), flags=cv2.INTER_CUBIC)
    for x in np.arange(-1.5, 1.51, 0.25):
        cv2.line(w, (int((x - xr[0]) * S), 0), (int((x - xr[0]) * S), w.shape[0]), (0, 255, 255) if abs(x * 2 - round(x * 2)) < 1e-6 else (120, 120, 120), 1)
        if abs(x * 2 - round(x * 2)) < 1e-6: cv2.putText(w, f"{x:g}", (int((x - xr[0]) * S) + 2, 15), 0, 0.5, (0, 255, 255), 1)
    for y in np.arange(-1, 3.01, 0.25):
        cv2.line(w, (0, int((yr[1] - y) * S)), (w.shape[1], int((yr[1] - y) * S)), (0, 255, 255) if abs(y * 2 - round(y * 2)) < 1e-6 else (120, 120, 120), 1)
        if abs(y * 2 - round(y * 2)) < 1e-6: cv2.putText(w, f"{y:g}", (2, int((yr[1] - y) * S) - 3), 0, 0.5, (0, 255, 255), 1)
    cv2.putText(w, f"cam{cam} f{fi}", (10, w.shape[0] - 10), 0, 0.8, (0, 0, 255), 2); tiles.append(w)
cv2.imwrite(out + "/rect.jpg", np.hstack(tiles), [cv2.IMWRITE_JPEG_QUALITY, 88])
