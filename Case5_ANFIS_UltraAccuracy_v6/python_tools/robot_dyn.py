"""2-link planar arm with gravity + gripper + two PID (parallel form, filtered D, N=100): Python twin of the Simscape model
(used to check the screenshot and to tune the gains).  Data: smiData of the TP, guide (b1, b2, gains), y points DOWN (gravity +y)."""
import numpy as np
from scipy.integrate import solve_ivp
from anfis_ik_train import ik, desired_trajectory, P

g = 9.81
L1 = L2 = 0.17
m1, I1c = 0.11549757185565818, 383.37283222137796e-6
d1 = np.hypot(85 - 11.750082126574055, 3.4035015878095916) * 1e-3
m2, I2c = 0.097873999921116006, 338.92397180073482e-6
d2 = np.hypot(85 - 17.516277345354261, 3.1669355908471291) * 1e-3
RHO = {"pla": 1240.0, "aluminium": 2700.0, "steel": 7850.0}
V_GRIP = 26847.0e-9; IZZ_GRIP = {"pla": 1240, "aluminium": 2700, "steel": 7850}
B = np.array([0.022, 0.007])
N_FILT = 100.0
ACT_TAU = 1e-3        # Simulink-PS Converter: input filter, order 2, time constant 0.001 s (read in the slx)

def plant_params(material="aluminium"):
    rho = RHO[material]; mg = rho * V_GRIP; Ig = rho * 3.017205e-3 * 1e-6
    m2c = m2 + mg; lc2 = (m2 * d2 + mg * L2) / m2c
    J2 = I2c + m2 * d2**2 + Ig + mg * L2**2                  # about joint 2 (TP formula)
    return dict(m1=m1, I1=I1c, lc1=d1, m2c=m2c, lc2=lc2, I2p=J2 - m2c * lc2**2, J2=J2, mg=mg)

def dynamics(q, qd, tau, p):
    q1, q2 = q; q1d, q2d = qd
    c2, s2 = np.cos(q2), np.sin(q2)
    a, b = p["m1"] * p["lc1"]**2 + p["I1"], p["m2c"]
    M11 = a + p["I2p"] + b * 0 + p["m2c"] * (L1**2 + p["lc2"]**2 + 2 * L1 * p["lc2"] * c2)
    M12 = p["I2p"] + p["m2c"] * (p["lc2"]**2 + L1 * p["lc2"] * c2)
    M22 = p["I2p"] + p["m2c"] * p["lc2"]**2
    h = -p["m2c"] * L1 * p["lc2"] * s2
    C = np.array([h * (2 * q1d * q2d + q2d**2), -h * q1d**2])
    G = np.array([-g * ((p["m1"] * p["lc1"] + p["m2c"] * L1) * np.cos(q1) + p["m2c"] * p["lc2"] * np.cos(q1 + q2)),
                  -g * p["m2c"] * p["lc2"] * np.cos(q1 + q2)])
    return np.linalg.solve(np.array([[M11, M12], [M12, M22]]), tau - C - G - B * qd)

def simulate(gains, ikm=ik, material="aluminium", T=16.0, dt_out=0.005, q0=None, act_tau=None, N=None, abort=1.5, method='Radau', rtol=1e-7, atol=1e-9, max_step=0.01, ffs=None):
    """gains = [[P1,I1,D1],[P2,I2,D2]]; ikm(x,y)->(th1d,th2d)"""
    p = plant_params(material); K = np.array(gains, float)
    tau_a = ACT_TAU if act_tau is None else act_tau
    Nf = N_FILT if N is None else N
    def thd(t):
        x, y = desired_trajectory(np.array([t])); a, b = ikm(x[0], y[0]); return np.array([a, b])
    if q0 is None: q0 = thd(0.0)
    # state: q(2), qd(2), integral(2), D-filter z(2), actuator filter a1(2), a2(2)
    def f(t, s):
        q, qd, xi, z, a1, a2 = s[:2], s[2:4], s[4:6], s[6:8], s[8:10], s[10:12]
        e = thd(t) - q
        u = K[:, 0] * e + K[:, 1] * xi + K[:, 2] * Nf * (e - z)
        if ffs is not None: u = u + np.array([np.interp(t, ffs[0], ffs[1][:, 0]), np.interp(t, ffs[0], ffs[1][:, 1])])
        if tau_a > 0: da1, da2, tq = (u - a1) / tau_a, (a1 - a2) / tau_a, a2        # 1/(tau s + 1)^2
        else: da1, da2, tq = np.zeros(2), np.zeros(2), u
        return np.concatenate([qd, dynamics(q, qd, tq, p), e, Nf * (e - z), da1, da2])
    s0 = np.concatenate([q0, [0, 0], [0, 0], thd(0.0) - q0, [0, 0], [0, 0]])
    ts = np.arange(0, T + 1e-9, dt_out)
    def blow(t, s): return abort - np.max(np.abs(thd(t) - s[:2]))
    blow.terminal = True
    sol = solve_ivp(f, (0, T), s0, method=method, t_eval=ts, rtol=rtol, atol=atol, max_step=max_step, events=blow)
    S = sol.y.T; thds = np.array([thd(t) for t in sol.t])
    e = thds - S[:, :2]
    tau = K[:, 0] * e + K[:, 1] * S[:, 4:6] + K[:, 2] * Nf * (e - S[:, 6:8])
    if ffs is not None: tau = tau + np.stack([np.interp(sol.t, ffs[0], ffs[1][:, 0]), np.interp(sol.t, ffs[0], ffs[1][:, 1])], axis=1)
    return dict(stable=bool(sol.t[-1] >= T - 1e-9), t=sol.t, q=S[:, :2], qd=S[:, 2:4], thd=thds, e=e, tau=tau, p=p)
