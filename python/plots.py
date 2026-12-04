import numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from quad_sim import simulate
import os
O = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "docs", "images") + os.sep
o, f = simulate("original"), simulate("fixed")
plt.rcParams.update({"font.size": 10, "axes.grid": True, "grid.alpha": .3})

# 1) altitude: original vs fixed
fig, ax = plt.subplots(1, 2, figsize=(11, 3.6))
ax[0].plot(o["t"], o["z"], color="#c0392b"); ax[0].set_title("Orijinal model (Lotus_SON.slx)")
ax[0].set_xlabel("t [s]"); ax[0].set_ylabel("z [m]")
ax[1].plot(f["t"], f["ref"]["z"], "k--", lw=1, label="referans")
ax[1].plot(f["t"], f["z"], color="#1f6fb2", label="z"); ax[1].set_title("Düzeltilmiş model")
ax[1].set_xlabel("t [s]"); ax[1].legend(); ax[1].set_ylim(0, 3.2)
fig.tight_layout(); fig.savefig(O + "irtifa_karsilastirma.png", dpi=150)

# 2) attitude tracking
fig, ax = plt.subplots(3, 1, figsize=(9, 6.5), sharex=True)
for a, k, lab in zip(ax, ("phi", "theta", "psi"), ("φ yuvarlanma", "θ yunuslama", "ψ sapma")):
    a.plot(f["t"], f["ref"][k], "k--", lw=1, label="referans"); a.plot(f["t"], f[k], color="#1f6fb2", label="ölçülen")
    a.set_ylabel(lab + " [rad]")
ax[0].legend(loc="upper right"); ax[-1].set_xlabel("t [s]")
fig.suptitle("Açı takibi (düzeltilmiş model)"); fig.tight_layout(); fig.savefig(O + "aci_takibi.png", dpi=150)

# 3) motor speeds
fig, ax = plt.subplots(figsize=(9, 3.2))
for i in range(4): ax.plot(f["t"], f["w"][:, i], lw=1, label=f"ω{i+1}")
ax.axhline(16, color="gray", ls=":", lw=1); ax.set_xlabel("t [s]"); ax.set_ylabel("ω [model birimi]")
ax.set_title("Motor hızları"); ax.legend(ncol=4, loc="lower right"); fig.tight_layout(); fig.savefig(O + "motor_hizlari.png", dpi=150)

# 4) 3D trajectory
fig = plt.figure(figsize=(7, 5.5)); a = fig.add_subplot(projection="3d")
sc = a.scatter(f["x"], f["y"], f["z"], c=f["t"], s=1, cmap="viridis")
a.set_xlabel("x [m]"); a.set_ylabel("y [m]"); a.set_zlabel("z [m]"); a.set_title("3B yörünge (konum kontrolü yok)")
fig.colorbar(sc, label="t [s]", shrink=.7); fig.tight_layout(); fig.savefig(O + "yorunge_3b.png", dpi=150)
print("ok")

# 5) position control: top view + x/y tracking
from quad_sim import WAYPOINTS
k = simulate("position", T=50)
fig = plt.figure(figsize=(11, 4.2))
a0 = fig.add_subplot(1, 2, 1)
a0.plot(k["x"], k["y"], color="#1f6fb2", lw=1.6, label="uçuş yolu")
wp = np.array([w[1:] for w in WAYPOINTS])
a0.plot(np.r_[wp[:, 0], wp[0, 0]], np.r_[wp[:, 1], wp[0, 1]], "k--", lw=0.8, label="rota")
a0.scatter(wp[:, 0], wp[:, 1], color="k", s=25, zorder=3)
for i, (t0, xw, yw) in enumerate(WAYPOINTS[:-1]):
    a0.annotate(f"{t0:.0f} s", (xw, yw), textcoords="offset points", xytext=(6, 6), fontsize=8)
a0.set_aspect("equal"); a0.set_xlabel("x [m]"); a0.set_ylabel("y [m]"); a0.set_title("Üstten görünüm"); a0.legend(loc="center")
a0.set_xlim(-0.6, 3.6); a0.set_ylim(-0.6, 3.6)
a1 = fig.add_subplot(2, 2, 2); a2 = fig.add_subplot(2, 2, 4, sharex=a1)
for a, key in ((a1, "x"), (a2, "y")):
    a.plot(k["t"], k["ref"][key], "k--", lw=1, label="hedef"); a.plot(k["t"], k[key], color="#1f6fb2", label=key)
    a.set_ylabel(f"{key} [m]")
a1.legend(loc="upper right", fontsize=8); a2.set_xlabel("t [s]"); a1.set_title("Konum takibi")
fig.tight_layout(); fig.savefig(O + "konum_kontrolu.png", dpi=150)

fig, ax = plt.subplots(2, 1, figsize=(9, 4.6), sharex=True)
ax[0].plot(k["t"], k["ref"]["phi"], "k--", lw=1, label="dış döngünün istediği φ")
ax[0].plot(k["t"], k["phi"], color="#1f6fb2", label="φ")
ax[0].plot(k["t"], k["ref"]["theta"], ":", color="#555555", lw=1, label="dış döngünün istediği θ")
ax[0].plot(k["t"], k["theta"], color="#e67e22", label="θ")
ax[0].set_ylabel("açı [rad]"); ax[0].legend(fontsize=7, ncol=2, loc="upper right")
ax[1].plot(k["t"], k["z"], color="#1f6fb2"); ax[1].axhline(2, color="k", ls="--", lw=1)
ax[1].set_ylabel("z [m]"); ax[1].set_xlabel("t [s]"); ax[1].set_ylim(1.5, 2.8)
fig.suptitle("Konum kontrolünde iç döngü (açı) ve irtifa"); fig.tight_layout(); fig.savefig(O + "konum_ic_dongu.png", dpi=150)
print("ok")
