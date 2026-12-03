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
