"""Scene of the ultrasound session in the frame of the static device, and the sensor point of the pendulum per frame.

Frame F: origin at the centre of static marker 87, z out of its face, x/y the marker's own axes (flipped if needed so y is up).
Lengths in sides of marker 126 unless multiplied by MARKER_MM."""
import sys, glob, cv2, numpy as np, pandas as pd
from bundle import unpack, ref_corners, body, proj, NG
from fscan import ippe
from pendulum import rot, W, H

SMALL_MM = 15.0                          # side of the 7x7 markers (28, 0, 87, 42), measured by the students; marker 126 measured at 25 mm (video gives 25.3)
SENSOR_B = np.array([0.12, 1.83, 0.30])  # midpoint of the two transducer faces in the marker-126 frame, sides (by eye from rect.jpg)

def undist(c, f, k):
    x = (np.asarray(c, float) - [W / 2, H / 2]) / f; xu = x
    for _ in range(20): xu = x / (1 + k * (xu ** 2).sum(-1, keepdims=True))
    return xu * f + [W / 2, H / 2]
def static_marker(det, i, f, k):
    c = np.nanmedian(det["c7x7"][:, i], 0); R, t, e = ippe(undist(c, f, k)[None], np.array([[f, 0, W / 2], [0, f, H / 2], [0, 0, 1.]]))
    return R[0], t[0], e[0]

def load(out):
    b = np.load(out + "/bundle.npz"); p = b["p"]; g = unpack(p); th = p[NG:]; v = np.load(out + "/video.npz")
    det1, det2 = np.load(out + "/det_cam1.npz"), np.load(out + "/det_cam2.npz")
    R1, r1, e1 = static_marker(det1, 87, g["f1"], g["k1"]); R2, r2, e2 = static_marker(det2, 42, g["f2"], g["k2"])
    R2 = np.einsum("ij,sjk->sik", g["R21"], R2); r2 = r2 @ g["R21"].T; o2 = g["t21"]
    R86 = R1[0]; up = np.array([0, -1.0, 0])
    if R86[:, 1] @ up < 0: R86 = R86 @ np.diag([-1., -1, 1])
    A, s126 = g["markers"][126]; RA = cv2.Rodrigues(A[:3])[0]; tA = A[3:6]; n, c = g["n"], g["c"]
    th = np.where(np.abs(th - np.nanmedian(th)) < 1.5, th, np.nan)
    small = float(np.mean([g['markers'][28][1], g['markers'][0][1]])); mm = SMALL_MM / small   # mm per length unit
    Rth = rot(n, th); info = dict(e87=e1, e42=e2, n87=R1[:, :, 2], n42=R2[:, :, 2], r1=r1[0], r2=r2[0], o2=o2)
    def build(s87):
        oF = s87 * r1[0]; toF = lambda X: (X - oF) @ R86
        Rb = np.einsum("ij,njk,kl->nil", R86.T, Rth, RA); tb = toF(body(tA[None], n, c, th)[:, 0])
        return dict(toF=toF, Rb=Rb, tb=tb, sensor=tb + Rb @ (s126 * SENSOR_B), oF=oF)
    S = dict(g=g, th=th, mm=mm, small=small, s126=s126, R86=R86, build=build, info=info, t=np.arange(len(th)) / 80 + float(v["lag1"]), axis_n=R86.T @ n, c=c, n=n,
             X126=lambda toF: toF(body(ref_corners(A, s126), n, c, th)), cams=((np.zeros(3), np.eye(3)), (o2, g["R21"])))
    return S

if __name__ == "__main__":
    np.set_printoptions(precision=3, suppress=True, linewidth=200); out = sys.argv[1]; S = load(out); g, I = S["g"], S["info"]
    print("f", g["f1"], g["f2"], "k", g["k1"], g["k2"], "sides", {m: round(float(s), 3) for m, (_, s) in g["markers"].items()})
    print("cam2 in cam1 frame", g["t21"], "angle between optical axes", np.degrees(np.arccos(g["R21"][2, 2])))
    print("87: reproj", I["e87"], "normals", I["n87"], "ray", I["r1"]); print("42: reproj", I["e42"], "normals (cam1 frame)", I["n42"], "ray", I["r2"], "cam2 origin", I["o2"])
    for i in range(2):
        for j in range(2): print(f"   angle between normals 87[{i}] and 42[{j}]: {np.degrees(np.arccos(I['n87'][i] @ I['n42'][j])):.1f} deg")
    B = S["build"](S["small"]); mm = S["mm"]; ok = ~np.isnan(S["th"])
    print(f"scale: {mm:.2f} mm per unit -> marker 126 = {mm * S['s126']:.1f} mm (measured: 25 mm; 7x7 are {SMALL_MM} mm)")
    print("sensor in F [mm]: min", np.nanmin(B["sensor"], 0) * mm, "max", np.nanmax(B["sensor"], 0) * mm, "| marker 42 centre", B["toF"](I["o2"] + S["small"] * I["r2"]) * mm)
    print("pivot radius to marker 126:", mm * np.linalg.norm(np.cross(g["markers"][126][0][3:6] - S["c"], S["n"])), "mm; theta range", np.degrees(np.nanmin(S["th"])), np.degrees(np.nanmax(S["th"])))
