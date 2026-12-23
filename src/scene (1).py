"""Interactive 3D scene (HTML) of the ultrasound session in the static-device frame, mm."""
import sys, numpy as np
import plotly.graph_objects as go
from scene import load
out = sys.argv[1]; S = load(out); mm = S["mm"]; B = S["build"](S["small"]); F = np.load(out + "/pointfit_us.npz"); I = S["info"]
ok = ~np.isnan(S["th"]); t = S["t"]; X126 = S["X126"](B["toF"]) * mm; sen = B["sensor"] * mm; tb = B["tb"] * mm; q = F["q_hand"]
SQ = np.array([[-1, 1, 0], [1, 1, 0], [1, -1, 0], [-1, -1, 0]]) / 2 * 15.0
c42 = B["toF"](I["o2"] + S["small"] * I["r2"]) * mm; m42 = SQ * [-1, 1, 1] + c42
def square(X, color, name): return go.Mesh3d(x=X[:, 0], y=X[:, 1], z=X[:, 2], i=[0, 0], j=[1, 2], k=[2, 3], color=color, opacity=.9, name=name, showlegend=True)
def line(P, color, name, width=4, **kw): P = np.atleast_2d(P); return go.Scatter3d(x=P[:, 0], y=P[:, 1], z=P[:, 2], mode=kw.pop("mode", "lines"), line=dict(color=color, width=width), name=name, **kw)
def cam(o, R, name, s=30):
    c = np.array([[-1, -.56, 1.5], [1, -.56, 1.5], [1, .56, 1.5], [-1, .56, 1.5]]) * s @ R.T + o; return line(np.vstack([o, c[0], c[1], o, c[2], c[3], o, c[0], c[3], c[2], c[1]]), "green", name, 3)
x0, x1, z0, z1, y0, y1 = -12, 19, c42[2], 0, -110, 25     # static box, approximate (by eye)
bx = np.array([[x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1], [x0, y0, z0], [x0, y1, z0], [x1, y1, z0], [x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1], [x0, y0, z1], [x0, y1, z1], [x0, y1, z0]])
idx = np.flatnonzero(ok); i0 = idx[len(idx) // 3]; idx = np.arange(i0, i0 + 660, 6); idx = idx[ok[idx]]
tri = lambda o, R, s: np.vstack([np.vstack([o, o + s * R[:, k], [np.nan] * 3]) for k in range(3)])
def dyn(i):
    return [square(X126[i], "crimson", "marker 126 (pendulum)"), line(tri(tb[i], B["Rb"][i], 25), "black", "pendulum body axes", 5),
            line(np.vstack([sen[i], q]), "magenta", "transducers → box side face (by-eye point)", 6, mode="lines+markers", marker=dict(size=4, color="magenta")),
            go.Scatter3d(x=[sen[i, 0]], y=[sen[i, 1] - 25], z=[sen[i, 2]], mode="text", text=[f"t = {t[i]:.2f} s   θ = {np.degrees(S['th'][i]):.1f}°   transducers→point = {np.linalg.norm(sen[i] - q):.0f} mm"], showlegend=False)]
oc = [B["toF"](o) * mm for o, _ in S["cams"]]; Rc = [S["R86"].T @ R for _, R in S["cams"]]; ac = B["toF"](S["c"]) * mm; an = S["axis_n"]
static = [square(SQ, "royalblue", "marker 87 (static, origin)"), square(m42, "navy", "marker 42 (static, back face)"), line(bx, "gray", "static box (approximate)", 3),
          line(tri(np.zeros(3), np.eye(3), 40), "royalblue", "static frame x,y,z", 6), line(sen[ok][::5], "magenta", "path of the transducers", 2), line(tb[ok][::5], "crimson", "path of marker 126", 2),
          line(np.vstack([ac - 250 * an, ac + 250 * an]), "gray", "swing axis", 3), cam(oc[0], Rc[0], "camera 1"), cam(oc[1], Rc[1], "camera 2")]
fig = go.Figure(data=static + dyn(idx[0]), frames=[go.Frame(data=dyn(i), traces=list(range(len(static), len(static) + 4)), name=str(k)) for k, i in enumerate(idx)])
fig.update_layout(title=f"Ultrasound session: pendulum pose relative to the static device — mm, assuming 7x7 markers are 15 mm (marker 126 = {mm * S['s126']:.1f} mm)",
                  scene=dict(aspectmode="data", xaxis_title="x [mm]", yaxis_title="y up [mm]", zaxis_title="z [mm]", camera=dict(up=dict(x=0, y=1, z=0), eye=dict(x=1.0, y=0.5, z=1.8))),
                  updatemenus=[dict(type="buttons", x=0.05, y=0.05, buttons=[dict(label="▶ play", method="animate", args=[None, dict(frame=dict(duration=60, redraw=True), fromcurrent=True)]), dict(label="⏸", method="animate", args=[[None], dict(mode="immediate", frame=dict(duration=0, redraw=False))])])],
                  sliders=[dict(steps=[dict(method="animate", label=f"{t[i]:.2f}", args=[[str(k)], dict(mode="immediate", frame=dict(duration=0, redraw=True))]) for k, i in enumerate(idx)], x=0.15, len=0.8, currentvalue=dict(prefix="t [s] = "))],
                  margin=dict(l=0, r=0, t=40, b=0), legend=dict(x=0, y=1))
fig.write_html(out + "/scene_3d.html", include_plotlyjs=True, auto_play=False)
print("cameras in F [mm]", np.round(oc, 0).tolist(), "pivot axis point", ac.round(0))
# pose table
import pandas as pd
from scipy.spatial.transform import Rotation
qd = np.full((len(t), 4), np.nan); qd[ok] = Rotation.from_matrix(B["Rb"][ok]).as_quat()
pd.DataFrame(dict(t_csv_s=t, cam1_frame=np.arange(len(t)), theta_deg=np.degrees(S["th"]), x_mm=tb[:, 0], y_mm=tb[:, 1], z_mm=tb[:, 2], qx=qd[:, 0], qy=qd[:, 1], qz=qd[:, 2], qw=qd[:, 3],
                  sensor_x_mm=sen[:, 0], sensor_y_mm=sen[:, 1], sensor_z_mm=sen[:, 2]))[ok].round(4).to_csv(out + "/pendulum_pose_in_fixed_frame.csv", index=False)
