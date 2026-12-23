"""Diagnostic of a static-marker fit: image rectified with the fitted homography next to the ideal pattern, with the cell grid."""
import sys, glob, cv2, numpy as np
from refine_static import median_image, UV
data, out, src = sys.argv[1], sys.argv[2], sys.argv[3]
rows = []
for cam, path in zip((1, 2), sorted(glob.glob(data + "/camara_*.mp4"))):
    img = median_image(path, 21)
    c = np.load(out + "/static_corners.npz")[f"cam{cam}_0"] if src == "inner" else np.load(f"{out}/static_cam{cam}.npz")["s0"]
    n, r, pad = 8, 50, 1.5   # cells, px per cell, margin in cells
    S = int((n + 2 * pad) * r)
    dst = np.float32([[(u + .5) * n * r + pad * r, (.5 - v) * n * r + pad * r] for u, v in UV])
    rect = cv2.warpPerspective(img, cv2.getPerspectiveTransform(c.astype(np.float32), dst), (S, S), flags=cv2.INTER_CUBIC).clip(0, 255).astype(np.uint8)
    ideal = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_6X6_50), 0, n * r)
    ideal = cv2.copyMakeBorder(ideal, int(pad * r), int(pad * r), int(pad * r), int(pad * r), cv2.BORDER_CONSTANT, value=255)
    a, b = cv2.cvtColor(rect, cv2.COLOR_GRAY2BGR), cv2.cvtColor(ideal, cv2.COLOR_GRAY2BGR)
    for im in (a, b):
        for k in range(n + 1):
            q = int(pad * r + k * r); cv2.line(im, (q, int(pad * r)), (q, int(pad * r + n * r)), (0, 255, 0), 1); cv2.line(im, (int(pad * r), q), (int(pad * r + n * r), q), (0, 255, 0), 1)
    cv2.putText(a, f"cam{cam} rectified image", (10, 30), 0, 0.9, (0, 0, 255), 2); cv2.putText(b, "ideal id 0", (10, 30), 0, 0.9, (0, 0, 255), 2)
    rows.append(np.hstack([a, b]))
cv2.imwrite(f"{out}/m0diag_{src}.jpg", np.hstack(rows), [cv2.IMWRITE_JPEG_QUALITY, 88])
