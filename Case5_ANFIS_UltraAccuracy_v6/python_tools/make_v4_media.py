import numpy as np, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
from robot_dyn import *
from tune import metrics
from eval_sets import tip_err
from anfis_ik_train import P as PATH
d = np.load("anfis_shared_params.npz"); SH = {k: d[k] for k in ("cx", "sx", "cy", "sy", "pqr1", "pqr2")}
def ikm(x, y):
    mx = np.exp(-(x - SH["cx"]) ** 2 / (2 * SH["sx"] ** 2)); my = np.exp(-(y - SH["cy"]) ** 2 / (2 * SH["sy"] ** 2))
    w = np.outer(mx, my).ravel(order="F"); wb = w / w.sum()
    return tuple((wb * (SH[f"pqr{k}"][:, 0] * x + SH[f"pqr{k}"][:, 1] * y + SH[f"pqr{k}"][:, 2])).sum() for k in (1, 2))
v3 = simulate([[19.2, 64, 0.842], [4.62, 15.4, 0.201]], N=1000, act_tau=1e-3, ikm=ikm)
v4 = simulate([[270, 3380, 3.22], [65, 812, 0.773]], N=5000, act_tau=1e-4, ikm=ikm)
for nm, r in (("v3", v3), ("v4", v4)):
    m = metrics(r); te = tip_err(r); e = np.degrees(r['e']); t = r['t']
    ss = max(np.abs(e[np.searchsorted(t, tt)]).max() for tt in (3.9, 7.9, 11.9, 15.9))
    print(f"{nm}: stable={r['stable']} rms {m['rms_e'][0]:.4f}/{m['rms_e'][1]:.4f} max {m['max_e'][0]:.3f}/{m['max_e'][1]:.3f} deg | tip rms {te[0]:.3f} max {te[1]:.2f} mm | settle<0.1deg {np.max(m['settle']):.2f}s | end of hold {ss:.1e} | tau pk {m['tau_peak'][0]:.2f}/{m['tau_peak'][1]:.2f}")
def tip(q): return np.cos(q[:, 0]) + np.cos(q[:, 0] + q[:, 1]), np.sin(q[:, 0]) + np.sin(q[:, 0] + q[:, 1])
fig, ax = plt.subplots(2, 2, figsize=(12, 8)); fig.suptitle("v3 (your last run) and v4 (new): tracking of the desired path", fontsize=14)
tri = np.vstack([PATH, PATH[:1]])
for a, (cx_, cy_, w_) in zip((ax[0, 0], ax[0, 1]), ((1.2, -1.0, 0.16), (0.3, -1.7, 0.12))):
    a.plot(tri[:, 0], tri[:, 1], "b", lw=3, alpha=.5, label="desired path"); x3, y3 = tip(v3["q"]); x4, y4 = tip(v4["q"])
    a.plot(x3, y3, "r", lw=1.4, label="v3 tip path"); a.plot(x4, y4, "g", lw=1.4, label="v4 tip path")
    a.set_xlim(cx_ - w_, cx_ + w_); a.set_ylim(cy_ + w_, cy_ - w_); a.set_aspect("equal"); a.grid(alpha=.3); a.set_title(f"zoom near P{'2' if cx_ > 1 else '1'}  (x, y in units of L)"); a.legend(fontsize=8)
t = v3["t"]
ax[1, 0].plot(t, 170 * np.hypot(*(np.array(tip(v3["q"])) - np.array(tip(v3["thd"])))), "r", label="v3"); ax[1, 0].plot(t, 170 * np.hypot(*(np.array(tip(v4["q"])) - np.array(tip(v4["thd"])))), "g", label="v4")
ax[1, 0].set_ylabel("tip position error (mm)"); ax[1, 0].set_xlabel("t (s)"); ax[1, 0].grid(alpha=.3); ax[1, 0].legend()
for nm, r, c in (("v3", v3, "r"), ("v4", v4, "g")):
    ax[1, 1].plot(r["t"], np.degrees(r["e"][:, 0]), c, label=f"{nm} joint 1"); ax[1, 1].plot(r["t"], np.degrees(r["e"][:, 1]), c + "--", label=f"{nm} joint 2")
ax[1, 1].set_xlim(3.9, 5.2); ax[1, 1].set_ylabel("angle error (deg)"); ax[1, 1].set_xlabel("t (s)   (first move P1 -> P2)"); ax[1, 1].grid(alpha=.3); ax[1, 1].legend(fontsize=8)
fig.tight_layout(); fig.savefig("v3_vs_v4.png", dpi=140); print("figure ok")
