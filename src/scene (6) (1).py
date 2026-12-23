"""3D visualisation (interactive HTML + static PNG) of the scene in the static-device frame, and the implied distances."""
import sys, numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
import plotly.graph_objects as go
from scene import load, seg_dist, CYL_RAD

out = sys.argv[1]; S = load(out); D = np.load(out + "/scene_dist.npz")
ok = ~np.isnan(S["th"]); t = S["t"]
d_axis, Q = seg_dist(S["radar"], S["cyl_top"], S["cyl_bot"]); d_surf = d_axis - CYL_RAD
Qs = Q + (S["radar"] - Q) * (CYL_RAD / d_axis)[:, None]          # nearest point on the cylinder surface
L = float(D["L"]) * 1e3; LFIT = float(D["Lfit"]) * 1e3             # mm per side: assumed marker size, and the pure gain fit to the radar
for k in ("tb", "radar", "cyl_top", "cyl_bot", "m86", "m80", "m0a", "m0b", "axis_c", "X29", "X28"): S[k] = S[k] * L
S["cam1"] = (S["cam1"][0] * L, S["cam1"][1]); S["cam2"] = (S["cam2"][0] * L, S["cam2"][1])
Q, Qs, d_surf, d_axis, RADIUS = Q * L, Qs * L, d_surf * L, d_axis * L, CYL_RAD * L

def square(X, color, name, op=0.9):
    return go.Mesh3d(x=X[:, 0], y=X[:, 1], z=X[:, 2], i=[0, 0], j=[1, 2], k=[2, 3], color=color, opacity=op, name=name, showlegend=True, flatshading=True)
def line(P, color, name, width=4, dash=None, mode="lines", **kw):
    P = np.atleast_2d(P); return go.Scatter3d(x=P[:, 0], y=P[:, 1], z=P[:, 2], mode=mode, line=dict(color=color, width=width, dash=dash), name=name, **kw)
def cam(pose, name, color, s=1.2 * L):
    o, R = pose; c = np.array([[-1, -.56, 1.5], [1, -.56, 1.5], [1, .56, 1.5], [-1, .56, 1.5]]) * s @ R.T + o
    P = np.vstack([o, c[0], c[1], o, c[2], c[3], o, c[0], c[3], c[2], c[1]])
    return line(P, color, name, 3)
def cylinder():
    a = np.linspace(0, 2 * np.pi, 30); y = np.array([S["cyl_bot"][1], S["cyl_top"][1]])
    X = S["cyl_top"][0] + RADIUS * np.cos(a)[None].repeat(2, 0); Z = S["cyl_top"][2] + RADIUS * np.sin(a)[None].repeat(2, 0)
    return go.Surface(x=X, y=y[:, None].repeat(30, 1), z=Z, colorscale=[[0, "silver"], [1, "silver"]], showscale=False, name="reflector (foil cylinder)", showlegend=True, opacity=0.95)
def triad(o, R, s=L):
    P = np.vstack([np.vstack([o, o + s * R[:, k], [np.nan] * 3]) for k in range(3)])
    return P

# one full swing cycle for the animation
i0 = 1100; idx = np.arange(i0, i0 + 344, 4); idx = idx[ok[idx]]
def dynamic(i):
    lab = f"t = {t[i]:.2f} s   θ = {np.degrees(S['th'][i]):.1f}°   radar→reflector = {d_surf[i]:.0f} mm"
    return [square(S["X29"][i], "crimson", "marker 29 (pendulum)"), square(S["X28"][i], "orange", "marker 28 (pendulum)"),
            line(triad(S["tb"][i], S["Rb"][i]), "black", "pendulum body axes", 5),
            line(np.vstack([S["radar"][i], Qs[i]]), "magenta", "radar → nearest reflector point", 6, mode="lines+markers", marker=dict(size=4, color="magenta")),
            go.Scatter3d(x=[S["radar"][i, 0]], y=[S["radar"][i, 1] - 0.8 * L], z=[S["radar"][i, 2]], mode="text", text=[lab], name="", showlegend=False)]
an = S["axis_n"]; ac = S["axis_c"]
static = [square(S["m86"], "royalblue", "marker 86 (static, origin)"), square(S["m80"], "navy", "marker 80 (static, back face)"),
          square(S["m0a"], "teal", "marker 0 (static, front)"), square(S["m0b"], "darkcyan", "marker 0 (static, back)"), cylinder(),
          line(triad(np.zeros(3), np.eye(3), 1.5 * L), "royalblue", "static frame axes x,y,z", 6),
          line(S["tb"][ok][::5], "crimson", "path of marker 29", 2), line(S["radar"][ok][::5], "magenta", "path of radar", 2),
          line(np.vstack([ac - 8 * L * an, ac + 8 * L * an]), "gray", "swing axis", 4, "dash"),
          cam(S["cam1"], "camera 1", "green"), cam(S["cam2"], "camera 2", "darkgreen")]
fig = go.Figure(data=static + dynamic(idx[0]), frames=[go.Frame(data=dynamic(i), traces=list(range(len(static), len(static) + 5)), name=str(k)) for k, i in enumerate(idx)])
fig.update_layout(title=f"Pendulum (radar) pose relative to the static device — mm (markers 29/28/0 = {L:.0f} mm, 86/80 = 15 mm, measured)",
                  scene=dict(aspectmode="data", xaxis_title="x [mm]", yaxis_title="y up [mm]", zaxis_title="z [mm]", camera=dict(up=dict(x=0, y=1, z=0), eye=dict(x=-1.2, y=0.5, z=1.6))),
                  updatemenus=[dict(type="buttons", x=0.05, y=0.05, buttons=[dict(label="▶ play", method="animate", args=[None, dict(frame=dict(duration=50, redraw=True), fromcurrent=True)]),
                                                                           dict(label="⏸", method="animate", args=[[None], dict(mode="immediate", frame=dict(duration=0, redraw=False))])])],
                  sliders=[dict(steps=[dict(method="animate", label=f"{t[i]:.2f}", args=[[str(k)], dict(mode="immediate", frame=dict(duration=0, redraw=True))]) for k, i in enumerate(idx)], x=0.15, len=0.8, currentvalue=dict(prefix="t [s] = "))],
                  margin=dict(l=0, r=0, t=40, b=0), legend=dict(x=0, y=1))
fig.write_html(out + "/scene_3d.html", include_plotlyjs=True, auto_play=False)

# static figure: two 3D views + distances
f = plt.figure(figsize=(17, 11))
for k, (el, az, ttl) in enumerate(((20, -60, "oblique view"), (90, -90, "top view (looking down −y)"))):
    ax = f.add_subplot(2, 2, k + 1, projection="3d")
    P = lambda X: (X[..., 0], X[..., 2], X[..., 1])   # plot with y up
    for X, c in ((S["m86"], "royalblue"), (S["m80"], "navy"), (S["m0a"], "teal"), (S["m0b"], "darkcyan")): ax.plot(*P(np.vstack([X, X[:1]])), c=c, lw=2)
    for i in idx[::10]:
        ax.plot(*P(np.vstack([S["X29"][i], S["X29"][i][:1]])), c="crimson", lw=1); ax.plot(*P(np.vstack([S["X28"][i], S["X28"][i][:1]])), c="orange", lw=1)
        ax.plot(*P(np.vstack([S["radar"][i], Qs[i]])), c="magenta", lw=.8)
    ax.plot(*P(S["radar"][ok]), c="magenta", lw=1, label="radar path"); ax.plot(*P(S["tb"][ok]), c="crimson", lw=1, label="marker 29 path")
    ax.plot(*P(np.vstack([S["cyl_top"], S["cyl_bot"]])), c="gray", lw=8, label="reflector")
    ax.plot(*P(np.vstack([ac - 8 * L * an, ac + 8 * L * an])), "k--", lw=1, label="swing axis")
    for (o, R), c, nm in ((S["cam1"], "g", "cam1"), (S["cam2"], "darkgreen", "cam2")):
        ax.plot(*P(np.vstack([o, o + 3 * L * R[:, 2]])), c=c, lw=2); ax.text(*P(o), nm)
    for j, c in enumerate("rgb"): ax.plot(*P(np.vstack([np.zeros(3), 1.5 * L * np.eye(3)[j]])), c=c, lw=3)
    ax.set_xlabel("x [mm]"); ax.set_ylabel("z [mm]"); ax.set_zlabel("y up [mm]"); ax.view_init(el, az); ax.set_title(ttl); ax.set_box_aspect((22, 24, 11)); ax.set_xlim(-11 * L, 11 * L); ax.set_ylim(-14 * L, 10 * L); ax.set_zlim(-3 * L, 8 * L)
    if k == 0: ax.legend(loc="upper left", fontsize=8)
ga, gb = D["A1"]                                                   # L1 gain [mm per side] and offset [mm] matching video to radar
dfit = ga * d_surf / L + gb
ax = f.add_subplot(2, 2, 3)
inl = D["inl"]; pk = D["peaks"]; trp = np.repeat(D["tr"][:, None], pk.shape[1], 1)
ax.plot(trp.ravel(), pk.ravel(), "x", ms=3, c="lightgray", label="all radar peaks"); ax.plot(D["tr"][inl], D["ysel"][inl], ".", ms=3, c="C0", label="peak kept by the robust fit")
ax.plot(t[ok], d_surf[ok], c="k", lw=1, label="video radar → reflector, geometric (no fit)")
ax.plot(t[ok], dfit[ok], c="magenta", lw=1, label=f"same after robust fit: {ga / L:.2f} · d {gb:+.0f} mm")
ax.set_ylabel("distance [mm]"); ax.set_xlabel("t [s] (CSV clock)"); ax.set_xlim(20, 40); ax.set_ylim(100, 360); ax.legend(loc="upper right", fontsize=8); ax.set_title("Video-implied distance (robust gain + offset) vs all radar peaks (zoom)")
ax = f.add_subplot(2, 2, 4)
xv = D["dv"] * L
ax.plot(np.repeat(xv[:, None], pk.shape[1], 1).ravel(), pk.ravel(), "x", ms=3, c="lightgray", label="all radar peaks"); ax.plot(xv[inl], D["ysel"][inl], ".", ms=3, c="C0", label="peak kept by the robust fit")
x = np.array([np.nanmin(xv), np.nanmax(xv)]); ax.plot(x, x, "k-", label="identity"); ax.plot(x, ga / L * x + gb, "m-", label=f"robust fit: {ga / L:.2f} · d {gb:+.0f} mm")
ax.set_xlabel("video distance radar → reflector surface [mm, geometric]"); ax.set_ylabel("radar peak distance [mm]"); ax.legend(fontsize=8); ax.set_title("Radar peaks vs video distance"); ax.set_ylim(100, 360)
f.tight_layout(); f.savefig(out + "/scene_3d.png", dpi=100)
