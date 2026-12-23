"""3D scene in the frame of the static device: pendulum pose per frame, radar and reflector positions, implied distances.

Frame F (static device): origin at the centre of marker 86, z out of the marker face (towards cam1), y up, x = y cross z
(marker 86 itself is mounted upside down, so F is the marker frame turned 180 deg about its normal). Lengths in sides of marker 29.
"""
import sys, glob, cv2, numpy as np, pandas as pd
from scipy.spatial.transform import Rotation
from bundle import unpack, ref_corners, body, proj, NG
from fscan import ippe, SQ
from pendulum import rot, W, H

# --- hand-measured inputs (see README of the analysis) ---
RADAR_B = np.array([-0.03, 1.55, -0.12])       # XE125 board centre in the marker-29 frame (from rectified images), sides
CYL_TOP_PX = {1: (818, 442), 2: (1047, 515)}   # centre of the cylinder's top rim in each camera, px (picked by eye, +-10 px)
CYL_LEN, CYL_RAD = 52 / 31, 9.5 / 31            # foil surface seen in cam2: about 52 mm tall, 19 mm across (in sides of marker 29)
MARKER_MM = 31.0                               # measured side of markers 29, 28 and 0, mm
SMALL = 15.0 / 31.0                            # markers 86 and 80 are 15 mm: side in units of marker 29
LAG1 = 3.971                                   # cam1 frame 0 in CSV time, s (from IMU pitch sync)

def undist(c, f, k):
    x = (np.asarray(c, float) - [W / 2, H / 2]) / f; xu = x
    for _ in range(20): xu = x / (1 + k * (xu ** 2).sum(-1, keepdims=True))
    return xu * f + [W / 2, H / 2]

def static_marker(corners, f, k):
    """Pose of a static marker from its 4 corners (px). IPPE returns the lower-error solution first."""
    R, t, e = ippe(undist(corners, f, k)[None], np.array([[f, 0, W / 2], [0, f, H / 2], [0, 0, 1.]]))
    return R[0, 0], t[0, 0], e[0]

def detector_corners(det, key, i):
    """Median of the detector's corners of a static marker over the video."""
    c = det[key][:, i]; c = c[~np.isnan(c[:, 0, 0])]; med = np.median(c, 0)
    return np.median(c[np.abs(c - med).max((1, 2)) < 3], 0)

def load(out):
    b = np.load(out + "/bundle.npz"); p = b["p"]; g = unpack(p); th = p[NG:]
    det1, det2 = np.load(out + "/det_cam1.npz"), np.load(out + "/det_cam2.npz")
    st1, st2 = np.load(out + "/static_cam1.npz"), np.load(out + "/static_cam2.npz")   # pattern alignment (dense.py), used for marker 0 only
    # fixed markers: 86 seen by cam1, 80 by cam2, on opposite faces; their size is known.
    R86, r1, e1 = static_marker(detector_corners(det1, "c7x7", 86), g["f1"], g["k1"])
    R80c2, r2c2, e2 = static_marker(detector_corners(det2, "c7x7", 80), g["f2"], g["k2"])
    R80, r2, o2 = g["R21"] @ R80c2, g["R21"] @ r2c2, g["t21"]
    n86 = R86[:, 2]
    s1 = s2 = SMALL
    sb1, sb2, _ = np.linalg.solve(np.c_[r1, -r2, -n86], o2)   # check only: sizes that would put 86 and 80 exactly back to back
    oF, RF = s1 * r1, R86 @ np.diag([-1., -1, 1])   # marker 86 is mounted upside down: turn 180 deg about its normal so that y is up
    toF = lambda X: (X - oF) @ RF
    # cylinder top centre by triangulation
    d1 = np.r_[(undist(CYL_TOP_PX[1], g["f1"], g["k1"]) - [W / 2, H / 2]) / g["f1"], 1]
    d2 = g["R21"] @ np.r_[(undist(CYL_TOP_PX[2], g["f2"], g["k2"]) - [W / 2, H / 2]) / g["f2"], 1]
    a, bb = np.linalg.lstsq(np.c_[d1, -d2], o2, rcond=None)[0]
    cyl_top = toF((a * d1 + o2 + bb * d2) / 2); gap = np.linalg.norm(a * d1 - o2 - bb * d2)
    cyl_bot = cyl_top - np.array([0, CYL_LEN, 0])
    # pendulum in F
    n, c = g["n"], g["c"]; RA = cv2.Rodrigues(g["A"][:3])[0]; tA = g["A"][3:6]
    Rth = rot(n, th)                                         # (N,3,3)
    Rb = np.einsum("ij,njk,kl->nil", RF.T, Rth, RA)          # body (marker 29) orientation in F
    tb = toF(body(tA[None], n, c, th)[:, 0])                 # marker 29 centre in F
    radar = tb + Rb @ RADAR_B
    # marker 0 (one on each face), located from its internal grid (dense.py). Side from assuming it is coplanar with 86 / 80.
    m0 = {}
    for cam, f, k, Rc, oc, nref, pref in ((1, g["f1"], g["k1"], np.eye(3), np.zeros(3), n86, s1 * r1), (2, g["f2"], g["k2"], g["R21"], o2, R80[:, 2], o2 + s2 * r2)):
        R, tt, e = ippe(undist((st1 if cam == 1 else st2)["s0"], f, k)[None], np.array([[f, 0, W / 2], [0, f, H / 2], [0, 0, 1.]]))
        tilts = [np.degrees(np.arccos((Rc @ R[0, j])[:, 2] @ nref)) for j in range(2)]
        j = int(np.argmin(tilts))   # a single small planar marker has two near-equivalent poses: keep the one facing like the small marker on the same face
        R0, ray = Rc @ R[0, j], Rc @ tt[0, j]
        s0c = (nref @ (pref - oc)) / (nref @ ray)   # check only: size that would make it coplanar with the small marker
        ctr = oc + ray                               # known side = 1
        m0[cam] = dict(X=toF(ref_corners(np.r_[cv2.Rodrigues(R0)[0].ravel(), ctr], 1.0)), s=s0c, e=e[0], tilt=tilts[j], proud=nref @ (ctr - pref))
    c80F = toF(o2 + s2 * r2)
    info = dict(s0_if_coplanar_cam1=m0[1]["s"], s0_if_coplanar_cam2=m0[2]["s"], m0_out_of_plane_cam1=m0[1]["proud"], m0_out_of_plane_cam2=m0[2]["proud"], s86_if_back_to_back=sb1, s80_if_back_to_back=sb2, m80_centre_in_F=c80F, tilt0_vs86=m0[1]["tilt"], tilt0_vs80=m0[2]["tilt"], e0_cam1=m0[1]["e"], e0_cam2=m0[2]["e"], e86=e1, e80=e2, thick=-c80F[2], normals=np.degrees(np.arccos(-n86 @ R80[:, 2])), cyl_gap=gap)
    S = dict(g=g, th=th, RF=RF, oF=oF, toF=toF, Rb=Rb, tb=tb, radar=radar, cyl_top=cyl_top, cyl_bot=cyl_bot, info=info,
             m0a=m0[1]["X"], m0b=m0[2]["X"],
             m86=toF(ref_corners(np.r_[cv2.Rodrigues(R86)[0].ravel(), s1 * r1], s1)),
             m80=toF(ref_corners(np.r_[cv2.Rodrigues(R80)[0].ravel(), o2 + s2 * r2], s2)),
             cam1=(toF(np.zeros(3)), RF.T), cam2=(toF(o2), RF.T @ g["R21"]),
             axis_n=RF.T @ n, axis_c=toF(c), t=np.arange(len(th)) / 80 + LAG1,
             X29=toF(body(ref_corners(g["A"]), n, c, th)), X28=toF(body(ref_corners(g["M"], g["s28"]), n, c, th)))
    return S

def l1_affine(x, y, iters=100):
    """L1 (least absolute deviations) fit y = a x + b by iteratively reweighted least squares."""
    A = np.c_[x, np.ones(len(x))]; p = np.linalg.lstsq(A, y, rcond=None)[0]
    for _ in range(iters):
        w = 1 / np.sqrt(np.maximum(np.abs(A @ p - y), 1e-4)); p = np.linalg.lstsq(A * w[:, None], y * w, rcond=None)[0]
    return p

def trimmed_affine(x, y, k=2.0, iters=50):
    """Robust y = a x + b: start from the L1 fit, drop points farther than k robust sigmas from the line, refit by least squares, repeat.
    Returns (a, b) and the inlier mask."""
    p = l1_affine(x, y); keep = np.ones(len(x), bool)
    for _ in range(iters):
        r = p[0] * x + p[1] - y; sig = 1.4826 * np.median(np.abs(r[keep] - np.median(r[keep])))
        new = np.abs(r) < k * sig
        if (new == keep).all(): break
        keep = new; p = np.polyfit(x[keep], y[keep], 1)
    return p, keep

def multipeak_affine(x, cand, p0, k=2.0, iters=50):
    """Robust y = a x + b when every frame has several candidate y (all radar peaks).
    x (N,), cand (N, P) with NaN padding. Each iteration takes, per frame, the candidate closest to the line, drops frames
    whose best candidate is farther than k robust sigmas, and refits by least squares. Returns (a, b), the chosen y (NaN if dropped)."""
    p = np.asarray(p0, float); keep_prev = None; has = ~np.isnan(x) & ~np.isnan(cand).all(1)
    for _ in range(iters):
        r = cand - (p[0] * x + p[1])[:, None]; r[~has] = np.inf
        j = np.nanargmin(np.abs(np.where(np.isnan(r), np.inf, r)), 1); best = r[np.arange(len(x)), j]
        ref = best[has & (np.abs(best) < np.inf)] if keep_prev is None else best[keep_prev]
        sig = 1.4826 * np.median(np.abs(ref - np.median(ref)))
        keep = has & (np.abs(best) < k * sig)
        y = cand[np.arange(len(x)), j]
        if keep_prev is not None and (keep == keep_prev).all(): break
        keep_prev = keep; p = np.polyfit(x[keep], y[keep], 1)
    return p, np.where(keep, y, np.nan)

def seg_dist(P, a, b):
    """Distance from points P (N,3) to segment ab, and the closest points."""
    ab = b - a; u = np.clip(((P - a) @ ab) / (ab @ ab), 0, 1); Q = a + u[:, None] * ab
    return np.linalg.norm(P - Q, axis=1), Q

if __name__ == "__main__":
    np.set_printoptions(precision=3, suppress=True, linewidth=200)
    data, out = sys.argv[1], sys.argv[2]; S = load(out); g = S["g"]
    print("fixed markers:", {k: np.round(v, 3) for k, v in S["info"].items()})
    print("cameras in F: cam1", S["cam1"][0], "cam2", S["cam2"][0])
    print("swing axis in F: direction", S["axis_n"], "point", S["axis_c"])
    print("cylinder top", S["cyl_top"], "bottom", S["cyl_bot"], " bottom reprojected in cam2:",
          proj((S["cyl_bot"] @ S["RF"].T + S["oF"] - g["t21"]) @ g["R21"], g["f2"], g["k2"]), "(picked ~ (1058, 685))")
    d_axis, Q = seg_dist(S["radar"], S["cyl_top"], S["cyl_bot"]); d_surf = d_axis - CYL_RAD
    bore = S["Rb"][:, :, 2]                                   # radar boresight = marker normal
    ok = ~np.isnan(S["th"])
    i0 = np.nanargmin(d_surf)
    print(f"radar position range in F: min {np.nanmin(S['radar'], 0)} max {np.nanmax(S['radar'], 0)}")
    print(f"radar -> cylinder surface: {np.nanmin(d_surf):.2f} .. {np.nanmax(d_surf):.2f} sides;  marker29 -> marker86 centres: {np.nanmin(np.linalg.norm(S['tb'], axis=1)):.2f} .. {np.nanmax(np.linalg.norm(S['tb'], axis=1)):.2f}")
    off = np.degrees(np.arccos(np.einsum("ni,ni->n", bore, (Q - S["radar"]) / d_axis[:, None])))
    print(f"angle between radar boresight and direction to the cylinder: {np.nanmin(off):.0f} .. {np.nanmax(off):.0f} deg (at closest approach {off[i0]:.0f})")
    # compare with radar
    df = pd.read_csv(glob.glob(data + "/*.csv")[0]); rad = np.load(out + "/radar.npz")
    tr = rad["epoch"][df.radar_frame.values] - df.timestamp.values[0] - 0.030
    dv = np.interp(tr, S["t"][ok], d_surf[ok], left=np.nan, right=np.nan); dr = df.distancia_m.values
    m = ~np.isnan(dv) & (df.intensidad_db.values > -32)
    L = (dv[m] @ dr[m]) / (dv[m] @ dv[m]); A = np.polyfit(dv[m], dr[m], 1)
    print(f"scale from radar (through origin): {L*1e3:.1f} mm per side, residual rms {np.sqrt(np.mean((L*dv[m]-dr[m])**2))*1e3:.1f} mm")
    print(f"affine: radar = {A[0]*1e3:.1f} mm/side * d_video {A[1]*1e3:+.1f} mm, residual rms {np.sqrt(np.mean((np.polyval(A, dv[m])-dr[m])**2))*1e3:.1f} mm; corr {np.corrcoef(dv[m], dr[m])[0,1]:.3f}")
    mm = MARKER_MM
    e = mm * dv[m] - dr[m] * 1e3; lo = dv[m] < np.percentile(dv[m], 20); hi = dv[m] > np.percentile(dv[m], 80)
    print(f"with marker 29 = {mm:.0f} mm: video - radar = {e.mean():+.1f} mm mean, {np.sqrt((e**2).mean()):.1f} rms; nearest 20%: {e[lo].mean():+.1f} mm, farthest 20%: {e[hi].mean():+.1f} mm")
    print(f"implied sizes: pendulum radius to marker 29 {mm*np.linalg.norm(np.cross(S['tb'][i0] - S['axis_c'], S['axis_n'])):.0f} mm, static box thickness {mm*S['info']['thick']:.0f} mm, cylinder diameter {2*mm*CYL_RAD:.0f} mm, length {mm*CYL_LEN:.0f} mm")
    q = np.full((len(S["th"]), 4), np.nan); q[ok] = Rotation.from_matrix(S["Rb"][ok]).as_quat()
    tab = pd.DataFrame(dict(t_s=S["t"], cam1_frame=np.arange(len(S["th"])), theta_deg=np.degrees(S["th"]),
                            x_mm=mm * S["tb"][:, 0], y_mm=mm * S["tb"][:, 1], z_mm=mm * S["tb"][:, 2], qx=q[:, 0], qy=q[:, 1], qz=q[:, 2], qw=q[:, 3],
                            radar_x_mm=mm * S["radar"][:, 0], radar_y_mm=mm * S["radar"][:, 1], radar_z_mm=mm * S["radar"][:, 2],
                            d_radar_to_cylinder_surface_mm=mm * d_surf, d_marker29_to_marker86_mm=mm * np.linalg.norm(S["tb"], axis=1)))
    tab.attrs = {}
    tab.round(4).to_csv(out + "/pendulum_pose_in_fixed_frame.csv", index=False)
    # gain + offset, robust, using ALL radar peaks of each frame (not only the detector's first one): per frame the peak closest
    # to the line is taken, frames with no peak near the line are dropped. The offset absorbs the error of the hand-placed points.
    P = max(df.n_picos); peaks = np.full((len(df), P), np.nan); pst = np.full((len(df), P), np.nan)
    for i, (a_, b_) in enumerate(zip(df.distancias_m, df.intensidades_db)):
        dd = [float(q) for q in str(a_).split(";")]; ss = [float(q) for q in str(b_).split(";")]
        peaks[i, :len(dd)] = np.array(dd) * 1e3; pst[i, :len(ss)] = ss
    v = ~np.isnan(dv); p0 = trimmed_affine(dv[v], dr[v] * 1e3)[0]
    for thr in (-40, -50, -60):
        cand = np.where(pst > thr, peaks, np.nan); A_, y_ = multipeak_affine(dv, cand, p0); k_ = ~np.isnan(y_); e_ = A_[0] * dv[k_] + A_[1] - y_[k_]
        first = np.isclose(y_[k_], dr[k_] * 1e3).mean()
        print(f"all peaks > {thr} dB: radar = {A_[0]:.1f} mm/side * d_video {A_[1]:+.1f} mm; frames kept {k_.sum()} of {v.sum()} ({(~np.isnan(cand).all(1) & v).sum()} have a peak); inlier rms {np.sqrt(np.mean(e_**2)):.1f} mm; chosen peak is the detector's first peak in {100*first:.0f}%")
        if thr == -50: A1, ysel = A_, y_
    inl = ~np.isnan(ysel)
    np.savez(out + "/scene_dist.npz", tr=tr, dv=dv, dr=dr, m=m, L=MARKER_MM / 1e3, Lfit=L, A=A, A1=A1, inl=inl, ysel=ysel, peaks=peaks, pst=pst)
