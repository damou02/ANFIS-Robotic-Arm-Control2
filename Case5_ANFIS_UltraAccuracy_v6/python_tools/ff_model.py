"""Feedforward torque as it will be built in Simulink: derivative filters (Transfer Fcn) on (theta_d - theta_d(0)) + inverse dynamics written as two Fcn expressions."""
import numpy as np
from scipy import signal
from robot_dyn import *
from anfis_ik_train import desired_trajectory

TAU_D = 5e-4          # derivative filter time constant (s)
def ff_constants(material="aluminium"):
    p = plant_params(material)
    c11 = p["I1"] + p["m1"] * p["lc1"] ** 2 + p["I2p"] + p["m2c"] * (L1 ** 2 + p["lc2"] ** 2)
    c12 = p["I2p"] + p["m2c"] * p["lc2"] ** 2
    k = p["m2c"] * L1 * p["lc2"]
    return dict(c11=c11, c12=c12, k=k, gA=g * (p["m1"] * p["lc1"] + p["m2c"] * L1), gB=g * p["m2c"] * p["lc2"], b1=B[0], b2=B[1])

def ff_expressions(c):
    f = lambda v: f"{v:.10g}"
    e1 = (f"({f(c['c11'])}+2*{f(c['k'])}*cos(u[2]))*u[5]+({f(c['c12'])}+{f(c['k'])}*cos(u[2]))*u[6]-{f(c['k'])}*sin(u[2])*(2*u[3]*u[4]+u[4]^2)"
          f"-{f(c['gA'])}*cos(u[1])-{f(c['gB'])}*cos(u[1]+u[2])+{f(c['b1'])}*u[3]")
    e2 = (f"({f(c['c12'])}+{f(c['k'])}*cos(u[2]))*u[5]+{f(c['c12'])}*u[6]+{f(c['k'])}*sin(u[2])*u[3]^2-{f(c['gB'])}*cos(u[1]+u[2])+{f(c['b2'])}*u[4]")
    return e1, e2

def eval_fcn(expr, u):                       # evaluates a Simulink Fcn expression text with numpy (u is 1-based in the text)
    import re
    py = re.sub(r"u\[(\d)\]", lambda m: f"u[{int(m.group(1)) - 1}]", expr).replace("^", "**")
    return eval(py, {"cos": np.cos, "sin": np.sin, "u": u})

def anfis_vec(xd, yd, SH):
    mx = np.exp(-(xd[:, None] - SH["cx"]) ** 2 / (2 * SH["sx"] ** 2)); my = np.exp(-(yd[:, None] - SH["cy"]) ** 2 / (2 * SH["sy"] ** 2))
    w = (my[:, :, None] * mx[:, None, :]).reshape(len(xd), -1); wb = w / w.sum(1, keepdims=True)        # k = i + n*j  (j slow, i fast)
    return np.stack([(wb * (SH[f"pqr{k}"][:, 0:1].T * xd[:, None] + SH[f"pqr{k}"][:, 1:2].T * yd[:, None] + SH[f"pqr{k}"][:, 2:3].T)).sum(1) for k in (1, 2)], axis=1)

def ff_series(SH, T=16.0, dt=1e-4, tau_d=TAU_D, material="aluminium"):
    t = np.arange(0, T + dt, dt); xd, yd = desired_trajectory(t)
    th = anfis_vec(xd, yd, SH)                                                          # ANFIS output on the fine grid
    d1 = signal.lti([1, 0], [tau_d, 1]); d2 = signal.lti([1, 0, 0], [tau_d ** 2, 2 * tau_d, 1])
    x0 = th[0]; v = np.zeros_like(th); a = np.zeros_like(th)
    for j in (0, 1):
        _, v[:, j], _ = signal.lsim(d1, th[:, j] - x0[j], t); _, a[:, j], _ = signal.lsim(d2, th[:, j] - x0[j], t)
    c = ff_constants(material); e1, e2 = ff_expressions(c)
    U = np.stack([th[:, 0], th[:, 1], v[:, 0], v[:, 1], a[:, 0], a[:, 1]], axis=1).T
    tau = np.stack([eval_fcn(e1, U), eval_fcn(e2, U)], axis=1)
    return t, tau, th, v, a

if __name__ == "__main__":
    # 1) the Fcn text must equal the inverse of the plant used in the simulation: M(q) qdd + C + G + B qd
    p = plant_params(); rng = np.random.default_rng(0); worst = 0
    for _ in range(200):
        q = rng.uniform(-2, 2, 2); qd = rng.uniform(-5, 5, 2); qdd = rng.uniform(-30, 30, 2)
        tau_fcn = np.array([eval_fcn(e, np.array([q[0], q[1], qd[0], qd[1], qdd[0], qdd[1]])) for e in ff_expressions(ff_constants())])
        qdd_back = dynamics(q, qd, tau_fcn, p); worst = max(worst, np.abs(qdd_back - qdd).max())
    print("Fcn expressions vs plant: acceleration recovered with max error %.2e rad/s^2" % worst)
    print(ff_expressions(ff_constants()))
