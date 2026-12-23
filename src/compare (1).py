"""Detect 6x6 and 7x7 ArUco markers in every frame (raw and sharpened image, raw preferred). One npz per video."""
import sys, time, cv2, numpy as np
from multiprocessing import Pool
import detect
from detect import sharpen

DICTS = {"6x6": cv2.aruco.DICT_6X6_250, "7x7": cv2.aruco.DICT_7X7_100}
N = 250

def run(args):
    path, out = args
    dets = {}
    for k, d in DICTS.items():
        detect.DICTIONARY = cv2.aruco.getPredefinedDictionary(d)
        dets[k] = detect.make_detector()
    cap = cv2.VideoCapture(path)
    fps = cap.get(cv2.CAP_PROP_FPS)
    res = {k: [] for k in DICTS}; pts = []
    t0 = time.time()
    while True:
        ok, frame = cap.read()
        if not ok: break
        pts.append(cap.get(cv2.CAP_PROP_POS_MSEC))
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        sh = sharpen(gray)
        for k, det in dets.items():
            c = np.full((N, 4, 2), np.nan, np.float32)
            for img in (sh, gray):  # raw last so it overrides
                found, ids, _ = det.detectMarkers(img)
                if ids is not None and len(ids):
                    c[ids.ravel()] = np.concatenate(found)
            res[k].append(c)
    np.savez_compressed(out, fps=fps, pts_ms=np.array(pts), **{f"c{k}": np.stack(v) for k, v in res.items()})
    return path, len(pts), time.time() - t0

if __name__ == "__main__":
    import glob
    ps = sorted(glob.glob(sys.argv[1] + "/camara_*.mp4"))
    with Pool(2) as pool:
        for r in pool.map(run, [(p, f"{sys.argv[2]}/det_cam{i+1}.npz") for i, p in enumerate(ps)]):
            print(r)
