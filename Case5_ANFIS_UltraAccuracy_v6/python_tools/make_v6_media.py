import numpy as np, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
from robot_dyn import *
from tune import metrics
from eval_sets import tip_err
from ff_model import ff_series
from anfis_ik_train import P as PATH
exec(open('make_v4_media.py').read().split("v3 = simulate")[0].split("from anfis_ik_train")[1].split("\n", 1)[1])      # ikm(), SH
t_ff, tau_ff, *_ = ff_series(SH); ffs = (t_ff, tau_ff)
runs = {"v3": simulate([[19.2, 64, 0.842], [4.62, 15.4, 0.201]], N=1000, act_tau=1e-3, ikm=ikm),
        "v5": simulate([[1080, 27000, 6.46], [260, 6500, 1.55]], N=10000, act_tau=5e-5, ikm=ikm),
        "v6": simulate([[1080, 27000, 6.46], [260, 6500, 1.55]], N=10000, act_tau=5e-5, ikm=ikm, ffs=ffs)}
for nm, r in runs.items():
    m = metrics(r); te = tip_err(r); e = np.degrees(r['e']); t = r['t']; ss = max(np.abs(e[np.searchsorted(t, tt)]).max() for tt in (3.9, 7.9, 11.9, 15.9))
    print(f"{nm}: stable={r['stable']} rms {m['rms_e'][0]:.5f}/{m['rms_e'][1]:.5f} max {m['max_e'][0]:.4f}/{m['max_e'][1]:.4f} deg | tip rms {te[0]:.4f} max {te[1]:.3f} mm | err first 0.5 s {np.abs(e[t<=0.5]).max():.4f} | end of hold {ss:.1e} | tau pk {m['tau_peak'][0]:.2f}/{m['tau_peak'][1]:.2f}")
def tip(q): return np.cos(q[:, 0]) + np.cos(q[:, 0] + q[:, 1]), np.sin(q[:, 0]) + np.sin(q[:, 0] + q[:, 1])
col = {"v3": "r", "v5": "orange", "v6": "g"}; tri = np.vstack([PATH, PATH[:1]])
fig, ax = plt.subplots(2, 2, figsize=(12, 8)); fig.suptitle("Tracking: v3 (your run), v5 (max feedback) and v6 (with feedforward)", fontsize=14)
for a, (cx_, cy_, w_) in zip((ax[0, 0], ax[0, 1]), ((1.2, -1.0, 0.16), (0.3, -1.7, 0.12))):
    a.plot(tri[:, 0], tri[:, 1], "b", lw=3, alpha=.5, label="desired path")
    for nm, r in runs.items(): a.plot(*tip(r["q"]), color=col[nm], lw=1.2, label=f"{nm} tip path")
    a.set_xlim(cx_ - w_, cx_ + w_); a.set_ylim(cy_ + w_, cy_ - w_); a.set_aspect("equal"); a.grid(alpha=.3); a.set_title(f"zoom near P{'2' if cx_ > 1 else '1'}  (units of L)"); a.legend(fontsize=8)
t = runs["v3"]["t"]
for nm, r in runs.items():
    ax[1, 0].semilogy(t, 170 * np.hypot(*(np.array(tip(r["q"])) - np.array(tip(r["thd"])))) + 1e-9, color=col[nm], lw=1, label=nm)
    ax[1, 1].plot(r["t"], np.degrees(r["e"][:, 1]), color=col[nm], label=f"{nm} joint 2")
ax[1, 0].set_ylim(1e-6, 30); ax[1, 0].set_ylabel("tip position error (mm)"); ax[1, 0].set_xlabel("t (s)"); ax[1, 0].grid(alpha=.3, which="both"); ax[1, 0].legend()
ax[1, 1].set_xlim(3.95, 4.7); ax[1, 1].set_ylabel("angle error joint 2 (deg)"); ax[1, 1].set_xlabel("t (s)   (first move P1 -> P2)"); ax[1, 1].grid(alpha=.3); ax[1, 1].legend(fontsize=8)
fig.tight_layout(); fig.savefig("v3_v5_v6.png", dpi=140); print("figure ok")
