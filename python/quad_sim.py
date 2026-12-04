"""Lotus quadcopter: Python port of the Simulink model Lotus_SON.slx.

Plant: 6-DOF Euler-angle model (incl. rotor gyroscopic term).
Control: 4 PID loops (z, roll, pitch, yaw) + mixer -> 4 motor speeds.

mode="original": block parameters exactly as saved in Lotus_SON.slx
mode="fixed":    minimal fixes needed for the vehicle to actually fly
mode="position": fixed model + outer x-y position loop (cascaded control) flying a square route
"""
import numpy as np
from scipy.integrate import solve_ivp

P = dict(m=2.160, l=0.225, g=9.81,
         b=0.04439,          # thrust coefficient (model units)
         d=0.00006194,       # drag-torque coefficient
         Jr=0.00005001,      # rotor inertia
         Ixx=0.050085919*2, Iyy=0.04440336*2, Izz=0.03208625*2,
         Ax=0.0, Ay=0.0, Az=0.0)
N_FILT = 100.0                 # PID derivative filter coefficient (Simulink default)
KEYS = ("z", "phi", "theta", "psi")

CONFIG = {
    "original": dict(pid=dict(z=(1.0, 1.0, 0.0), phi=(1.55, 0.35, 0.56),
                              theta=(1.55, 0.35, 0.56), psi=(1.8, 0.2, 0.0)),
                     w_max=1.6, hover_ff=False, signed_sqrt=True, yaw_lim=None),
    "fixed":    dict(pid=dict(z=(5.0, 1.0, 3.0), phi=(1.55, 0.35, 0.56),
                              theta=(1.55, 0.35, 0.56), psi=(1.8, 0.2, 0.6)),
                     w_max=16.0, hover_ff=True, signed_sqrt=False, yaw_lim=0.03, x_fix=True),
    "position": dict(pid=dict(z=(5.0, 1.0, 3.0), phi=(1.55, 0.35, 0.56),
                              theta=(1.55, 0.35, 0.56), psi=(1.8, 0.2, 0.6)),
                     w_max=16.0, hover_ff=True, signed_sqrt=False, yaw_lim=0.03, x_fix=True,
                     pos=dict(kp=1.0, kd=2.0, a_max=3.0, tilt_max=0.30)),
}
CONFIG["original"]["x_fix"] = False

# Square route for the position mode: (start time [s], x [m], y [m])
WAYPOINTS = [(0.0, 0.0, 0.0), (8.0, 3.0, 0.0), (18.0, 3.0, 3.0), (28.0, 0.0, 3.0), (38.0, 0.0, 0.0)]


def waypoint(t):
    wx, wy = WAYPOINTS[0][1:]
    for t0, x, y in WAYPOINTS:
        if t >= t0:
            wx, wy = x, y
    return wx, wy


def refs(t, mode="fixed"):
    """Reference signals (Signal Builder blocks + constant altitude)."""
    if mode == "position":
        return dict(z=2.0, phi=0.0, theta=0.0, psi=0.0)
    pulse = lambda t0, t1, a: a if t0 <= t < t1 else 0.0
    return dict(z=2.0, phi=pulse(9.9, 20.1, 0.199),
                theta=pulse(10.0, 40.0, 0.199), psi=pulse(4.7, 9.9, 0.2))


def make_rhs(cfg, p=P, mode="fixed"):
    s45 = np.sin(np.pi / 4)
    pid, w_max = cfg["pid"], cfg["w_max"]

    def controller(t, s):
        phi, th, psi = s[0:3]
        z = s[8]
        ie, xf = s[12:16], s[16:20]
        r = refs(t, mode)
        if "pos" in cfg:
            # outer loop: position error -> desired acceleration -> desired roll / pitch
            x, y, vx, vy = s[6], s[7], s[9], s[10]
            xr, yr = waypoint(t)
            c = cfg["pos"]
            ax = np.clip(c["kp"] * (xr - x) - c["kd"] * vx, -c["a_max"], c["a_max"])
            ay = np.clip(c["kp"] * (yr - y) - c["kd"] * vy, -c["a_max"], c["a_max"])
            cps, sps = np.cos(psi), np.sin(psi)
            # inverse of the small-angle translational dynamics:
            #   ax = g(theta cos psi + phi sin psi),  ay = g(theta sin psi - phi cos psi)
            r["theta"] = np.clip((ax * cps + ay * sps) / p["g"], -c["tilt_max"], c["tilt_max"])
            r["phi"] = np.clip((ax * sps - ay * cps) / p["g"], -c["tilt_max"], c["tilt_max"])
        meas = dict(z=z, phi=phi, theta=th, psi=psi)
        u, e_vec = {}, np.zeros(4)
        for k, key in enumerate(KEYS):
            e = r[key] - meas[key]
            Kp, Ki, Kd = pid[key]
            u[key] = Kp * e + Ki * ie[k] + Kd * N_FILT * (e - xf[k])
            e_vec[k] = e
        uz = u["z"] + (p["m"] * p["g"] if cfg["hover_ff"] else 0.0)
        upsi = u["psi"] if cfg["yaw_lim"] is None else np.clip(u["psi"], -cfg["yaw_lim"], cfg["yaw_lim"])
        # mixer (same structure as the Simulink model)
        t1 = uz / (np.cos(phi) * np.cos(th)) / (4 * p["b"])
        t2 = u["phi"] / (4 * p["b"] * s45 * p["l"])
        t3 = u["theta"] / (4 * p["b"] * s45 * p["l"])
        t4 = upsi / (4 * p["d"])
        w2 = np.array([t1 + t2 + t3 + t4, t1 - t2 + t3 - t4,
                       t1 - t2 - t3 + t4, t1 + t2 - t3 - t4])
        if cfg["signed_sqrt"]:            # original: Signed Sqrt -> Saturation(+-w_max)
            w = np.clip(np.sign(w2) * np.sqrt(np.abs(w2)), -w_max, w_max)
        else:                             # fixed: motors cannot spin backwards
            w = np.sqrt(np.clip(w2, 0.0, w_max ** 2))
        return w, e_vec

    def rhs(t, s):
        phi, th, psi, dphi, dth, dpsi, x, y, z, dx, dy, dz = s[:12]
        xf = s[16:20]
        w, e_vec = controller(t, s)
        W = w ** 2
        U1 = p["b"] * W.sum()
        U2 = p["b"] * s45 * (W[0] - W[1] - W[2] + W[3])
        U3 = p["b"] * s45 * (W[0] + W[1] - W[2] - W[3])
        U4 = p["d"] * (W[0] - W[1] + W[2] - W[3])
        Or = w[0] - w[1] + w[2] - w[3]
        ddphi = (p["l"] * U2 + p["Jr"] * Or * dth + dth * dpsi * (p["Iyy"] - p["Izz"])) / p["Ixx"]
        ddth = (p["l"] * U3 - p["Jr"] * Or * dphi + dphi * dpsi * (p["Izz"] - p["Ixx"])) / p["Iyy"]
        ddpsi = (U4 + dth * dphi * (p["Ixx"] - p["Iyy"])) / p["Izz"]
        if cfg["x_fix"]:   # standard ZYX rotation: +cos(phi) sin(theta) cos(psi)
            ddx = U1 / p["m"] * (np.sin(phi) * np.sin(psi) + np.cos(phi) * np.sin(th) * np.cos(psi)) - p["Ax"] / p["m"] * dx
        else:              # as in the Simulink X-acceleration block (sign of the sin(theta) term flipped)
            ddx = U1 / p["m"] * (np.sin(phi) * np.sin(psi) - np.cos(phi) * np.sin(th) * np.cos(psi)) - p["Ax"] / p["m"] * dx
        ddy = U1 / p["m"] * (-np.sin(phi) * np.cos(psi) + np.cos(phi) * np.sin(psi) * np.sin(th)) - p["Ay"] / p["m"] * dy
        ddz = -p["g"] + np.cos(th) * np.cos(phi) * U1 / p["m"] - p["Az"] / p["m"] * dz
        dxf = N_FILT * (e_vec - xf)
        return np.concatenate([[dphi, dth, dpsi, ddphi, ddth, ddpsi, dx, dy, dz, ddx, ddy, ddz], e_vec, dxf])

    return rhs, controller


def simulate(mode="fixed", T=60.0, dt=0.01):
    cfg = CONFIG[mode]
    rhs, controller = make_rhs(cfg, mode=mode)
    t = np.arange(0.0, T + dt / 2, dt)
    sol = solve_ivp(rhs, (0.0, T), np.zeros(20), t_eval=t, max_step=0.005, rtol=1e-7, atol=1e-9)
    w = np.array([controller(ti, si)[0] for ti, si in zip(sol.t, sol.y.T)])
    R = {k: np.array([refs(ti, mode)[k] for ti in sol.t]) for k in KEYS}
    if mode == "position":
        # roll/pitch references are generated inside the controller; recompute them for plotting
        _, ctrl = make_rhs(cfg, mode=mode)
        R["phi"], R["theta"] = _attitude_refs(cfg, sol)
        R["x"] = np.array([waypoint(ti)[0] for ti in sol.t])
        R["y"] = np.array([waypoint(ti)[1] for ti in sol.t])
    return dict(t=sol.t, phi=sol.y[0], theta=sol.y[1], psi=sol.y[2],
                x=sol.y[6], y=sol.y[7], z=sol.y[8], vx=sol.y[9], vy=sol.y[10], w=w, ref=R)


def _attitude_refs(cfg, sol, p=P):
    c = cfg["pos"]
    phr, thr = [], []
    for ti, si in zip(sol.t, sol.y.T):
        xr, yr = waypoint(ti)
        ax = np.clip(c["kp"] * (xr - si[6]) - c["kd"] * si[9], -c["a_max"], c["a_max"])
        ay = np.clip(c["kp"] * (yr - si[7]) - c["kd"] * si[10], -c["a_max"], c["a_max"])
        cps, sps = np.cos(si[2]), np.sin(si[2])
        thr.append(np.clip((ax * cps + ay * sps) / p["g"], -c["tilt_max"], c["tilt_max"]))
        phr.append(np.clip((ax * sps - ay * cps) / p["g"], -c["tilt_max"], c["tilt_max"]))
    return np.array(phr), np.array(thr)


if __name__ == "__main__":
    for mode in ("original", "fixed", "position"):
        r = simulate(mode)
        i = -1
        print(f"{mode:8s}  z(60s)={r['z'][i]:10.2f} m   max|phi|={abs(r['phi']).max():.3f} rad")
