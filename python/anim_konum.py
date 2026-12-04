import os
import numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
from quad_sim import simulate, WAYPOINTS
f = simulate("position", T=50)
t = f["t"]; idx = np.arange(0, len(t), 40)   # 0.4 s per frame -> 126 frames
def R(phi, th, psi):
    cf, sf, ct, st, cp, sp = np.cos(phi), np.sin(phi), np.cos(th), np.sin(th), np.cos(psi), np.sin(psi)
    return np.array([[cp*ct, cp*st*sf - sp*cf, cp*st*cf + sp*sf],
                     [sp*ct, sp*st*sf + cp*cf, sp*st*cf - cp*sf],
                     [-st, ct*sf, ct*cf]])
L = 0.35
arms = np.array([[np.cos(a), np.sin(a), 0] for a in np.deg2rad([45, 135, 225, 315])]) * L
wp = np.array([w[1:] for w in WAYPOINTS])
fig = plt.figure(figsize=(10, 4.6))
ax3 = fig.add_subplot(1, 2, 1, projection="3d"); axp = fig.add_subplot(2, 2, 2); axz = fig.add_subplot(2, 2, 4)
axp.plot(t, f["ref"]["x"], "k--", lw=.8); axp.plot(t, f["x"], color="#1f6fb2", label="x")
axp.plot(t, f["ref"]["y"], "k:", lw=.8); axp.plot(t, f["y"], color="#e67e22", label="y")
axp.set_ylabel("konum [m]"); axp.legend(fontsize=7, loc="upper right")
axz.plot(t, f["z"], color="#1f6fb2"); axz.set_ylabel("z [m]"); axz.set_ylim(1.5, 2.8); axz.set_xlabel("t [s]")
cursors = [a.axvline(0, color="k", lw=.8) for a in (axp, axz)]
for a in (axp, axz): a.grid(alpha=.3); a.tick_params(labelsize=7)
def draw(n):
    i = idx[n]; ax3.cla()
    p = np.array([f["x"][i], f["y"][i], f["z"][i]]); Rm = R(f["phi"][i], f["theta"][i], f["psi"][i])
    ax3.plot(np.r_[wp[:, 0], wp[0, 0]], np.r_[wp[:, 1], wp[0, 1]], 2.0, "k--", lw=.7)
    ax3.plot(f["x"][:i+1], f["y"][:i+1], f["z"][:i+1], color="gray", lw=1)
    for a, c in zip(arms, ["#c0392b", "#c0392b", "#2c3e50", "#2c3e50"]):
        e = p + Rm @ a; ax3.plot(*zip(p, e), color=c, lw=3); ax3.scatter(*e, color=c, s=20)
    up = p + Rm @ np.array([0, 0, .3]); ax3.plot(*zip(p, up), color="#27ae60", lw=1.5)
    ax3.set_xlim(-0.8, 3.8); ax3.set_ylim(-0.8, 3.8); ax3.set_zlim(0, 3)
    ax3.set_title(f"Konum kontrolü: kare rota  t = {t[i]:4.1f} s", fontsize=10)
    ax3.set_xlabel("x"); ax3.set_ylabel("y"); ax3.set_zlabel("z"); ax3.tick_params(labelsize=6)
    for c in cursors: c.set_xdata([t[i], t[i]])
    return []
fig.tight_layout(); fig.subplots_adjust(top=0.9)
ani = FuncAnimation(fig, draw, frames=len(idx))
ani.save(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "docs", "images", "lotus_konum_kontrolu.gif"), writer=PillowWriter(fps=12), dpi=80)
print("saved")
