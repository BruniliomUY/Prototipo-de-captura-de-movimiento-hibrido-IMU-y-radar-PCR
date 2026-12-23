"""ArUco detection in every frame of a video."""
import cv2
import numpy as np

DICTIONARY = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_7X7_50)
N_IDS = 50


def make_detector():
    p = cv2.aruco.DetectorParameters()
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    p.adaptiveThreshWinSizeMax = 83
    p.adaptiveThreshWinSizeStep = 4
    p.adaptiveThreshConstant = 3
    p.minMarkerPerimeterRate = 0.02
    p.polygonalApproxAccuracyRate = 0.08
    p.perspectiveRemoveIgnoredMarginPerCell = 0.3
    p.errorCorrectionRate = 0.8
    return cv2.aruco.ArucoDetector(DICTIONARY, p)


def sharpen(gray):
    """Unsharp mask, to recover edges in defocused and motion-blurred frames."""
    return cv2.addWeighted(gray, 2.5, cv2.GaussianBlur(gray, (0, 0), 5), -1.5, 0)


def detect(path):
    """Return fps and corners (T, N_IDS, 4, 2) in px, NaN where a marker is not detected."""
    cap = cv2.VideoCapture(path)
    detector = make_detector()
    corners = []
    while (frame := cap.read()[1]) is not None:
        c = np.full((N_IDS, 4, 2), np.nan, np.float32)
        found, ids, _ = detector.detectMarkers(sharpen(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)))
        if ids is not None:
            c[ids.ravel()] = np.concatenate(found)
        corners.append(c)
    return cap.get(cv2.CAP_PROP_FPS), np.stack(corners)
