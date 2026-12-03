import os
import numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
from quad_sim import simulate, P
f = simulate("fixed")
t = f["t"]; idx = np.arange(0, len(t), 50)   # 0.5 s per frame -> 120 frames
def R(phi, th, psi):
    cf, sf, ct, st, cp, sp = np.cos(phi), np.sin(phi), np.cos(th), np.sin(th), np.cos(psi), np.sin(psi)
    return np.array([[cp*ct, cp*st*sf - sp*cf, cp*st*cf + sp*sf],
                     [sp*ct, sp*st*sf + cp*cf, sp*st*cf - cp*sf],
                     [-st, ct*sf, ct*cf]])
L = 0.6  # drawn arm length (scaled up for visibility)
arms = np.array([[np.cos(a), np.sin(a), 0] for a in np.deg2rad([45, 135, 225, 315])]) * L
fig = plt.figure(figsize=(10, 4.6))
ax3 = fig.add_subplot(1, 2, 1, projection="3d"); axz = fig.add_subplot(3, 2, 2); axa = fig.add_subplot(3, 2, 4); axw = fig.add_subplot(3, 2, 6)
axz.plot(t, f["z"], color="#1f6fb2"); axz.set_ylabel("z [m]"); axz.set_ylim(0, 3)
for k, c in zip(("phi", "theta", "psi"), ("#1f6fb2", "#e67e22", "#27ae60")): axa.plot(t, f[k], color=c, label=k)
axa.set_ylabel("açı [rad]"); axa.legend(fontsize=7, ncol=3, loc="upper right")
for i in range(4): axw.plot(t, f["w"][:, i], lw=.8)
axw.set_ylabel("ω"); axw.set_xlabel("t [s]")
cursors = [a.axvline(0, color="k", lw=.8) for a in (axz, axa, axw)]
for a in (axz, axa, axw): a.grid(alpha=.3); a.tick_params(labelsize=7)
def draw(n):
    i = idx[n]; ax3.cla()
    p = np.array([f["x"][i], f["y"][i], f["z"][i]]); Rm = R(f["phi"][i], f["theta"][i], f["psi"][i])
    j0 = max(0, i - 400); ax3.plot(f["x"][j0:i+1], f["y"][j0:i+1], f["z"][j0:i+1], color="gray", lw=1)
    cols = ["#c0392b", "#c0392b", "#2c3e50", "#2c3e50"]
    for a, c in zip(arms, cols):
        e = p + Rm @ a; ax3.plot(*zip(p, e), color=c, lw=3); ax3.scatter(*e, color=c, s=25)
    up = p + Rm @ np.array([0, 0, .4]); ax3.plot(*zip(p, up), color="#27ae60", lw=1.5)
    s = 2.5; ax3.set_xlim(p[0]-s, p[0]+s); ax3.set_ylim(p[1]-s, p[1]+s); ax3.set_zlim(0, 3.5)
    ax3.set_title(f"Lotus quadcopter  t = {t[i]:4.1f} s", fontsize=10)
    ax3.set_xlabel("x"); ax3.set_ylabel("y"); ax3.set_zlabel("z"); ax3.tick_params(labelsize=6)
    for c in cursors: c.set_xdata([t[i], t[i]])
    return []
fig.tight_layout()
ani = FuncAnimation(fig, draw, frames=len(idx))
ani.save(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "docs", "images", "lotus_ucus.gif"), writer=PillowWriter(fps=12), dpi=80)
print("saved")
