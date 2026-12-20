"""Python preview of the robot animation: default gains (Case 2/4) vs high-accuracy gains (Case 5 v3), same ANFIS IKM.
The dynamic model (2 links + gripper + gravity + PID) was checked against the Simulink animation of Case 4."""
import numpy as np, matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, FFMpegWriter
from matplotlib.patches import Polygon
from robot_dyn import *
from anfis_ik_train import anfis_eval, P as PATH

d = np.load("anfis_shared_params.npz"); SH = {k: d[k] for k in ("cx", "sx", "cy", "sy", "pqr1", "pqr2")}
def ikm_anfis(x, y):                    # the shared 8x8 ANFIS of the block, rule order k = i + n*j
    mx = np.exp(-(x - SH["cx"]) ** 2 / (2 * SH["sx"] ** 2)); my = np.exp(-(y - SH["cy"]) ** 2 / (2 * SH["sy"] ** 2))
    w = np.outer(mx, my).ravel(order="F"); wb = w / w.sum()
    return tuple((wb * (SH[f"pqr{k}"][:, 0] * x + SH[f"pqr{k}"][:, 1] * y + SH[f"pqr{k}"][:, 2])).sum() for k in (1, 2))

K_DEF = [[19.2, 64, 0.842], [4.62, 15.4, 0.201]]; K_HA = [[1080, 27000, 6.46], [260, 6500, 1.55]]   # v3 (N=1000, torque filter 1 ms) and v5 (N=10000, torque filter 0.05 ms)
from ff_model import ff_series
_t, _tau, *_ = ff_series(SH); FFS = (_t, _tau)
runs = {"Case 5 v3 (your run)": simulate(K_DEF, ikm=ikm_anfis, N=1000), "Case 5 v6 (feedforward, ultra accuracy)": simulate(K_HA, ikm=ikm_anfis, N=10000, act_tau=5e-5, ffs=FFS)}
t = list(runs.values())[0]["t"]
def tip(q): return np.cos(q[:,0]) + np.cos(q[:,0]+q[:,1]), np.sin(q[:,0]) + np.sin(q[:,0]+q[:,1])      # units of L
def elbow(q): return np.cos(q[:,0]), np.sin(q[:,0])

# ---------------- static comparison figure
fig, ax = plt.subplots(3, 1, figsize=(10, 9), sharex=True)
for (name, r), c in zip(runs.items(), ("tab:red", "tab:green")):
    ax[0].plot(t, np.degrees(r["q"][:, 0]), c, lw=1.2, label=name)
    ax[1].plot(t, np.degrees(r["q"][:, 1]), c, lw=1.2, label=name)
    ax[2].semilogy(t, np.degrees(np.hypot(r["e"][:, 0], r["e"][:, 1])) + 1e-6, c, lw=1.0, label=name)
r0 = list(runs.values())[0]
ax[0].plot(t, np.degrees(r0["thd"][:, 0]), "b", lw=2, alpha=.5, label="desired (ANFIS IKM)"); ax[1].plot(t, np.degrees(r0["thd"][:, 1]), "b", lw=2, alpha=.5)
ax[0].set_ylabel(r"$\theta_1$ (deg)"); ax[1].set_ylabel(r"$\theta_2$ (deg)"); ax[2].set_ylabel(r"$\sqrt{e_1^2+e_2^2}$ (deg)"); ax[2].set_xlabel("t (s)"); ax[2].set_ylim(1e-6, 30)
ax[0].legend(fontsize=8, ncol=3); ax[0].set_title("Tracking accuracy, aluminium gripper (Python dynamic model of the Simscape robot)")
for a in ax: a.grid(alpha=.3, which="both")
fig.tight_layout(); fig.savefig("accuracy_comparison.png", dpi=150); plt.close(fig)

# ---------------- animation (mp4)
idx = np.arange(0, len(t), 8)
fig = plt.figure(figsize=(12, 6.6))
gs = fig.add_gridspec(2, 2, height_ratios=[3, 1.2])
axs = [fig.add_subplot(gs[0, 0]), fig.add_subplot(gs[0, 1])]
axe = fig.add_subplot(gs[1, :])
names = list(runs); arts = []
for a, name in zip(axs, names):
    r = runs[name]; a.set_aspect("equal"); a.set_xlim(-0.7, 2.2); a.set_ylim(1.0, -2.2)   # y down, as in the Simulink animation
    a.grid(alpha=.3); a.set_title(name, fontsize=11); a.set_xlabel("x (units of L)"); a.set_ylabel("y (up = negative y)")
    a.add_patch(Polygon(PATH, closed=True, fill=False, ec="b", lw=2.2, label="desired path"))
    tr, = a.plot([], [], "r-", lw=1.3, label="tip path"); links, = a.plot([], [], "k-o", lw=6, ms=9, label="robot links")
    grip = a.plot([], [], "s", color="darkorange", ms=13)[0]; txt = a.text(0.02, 0.98, "", transform=a.transAxes, fontsize=9, family="monospace", va="top")
    a.legend(loc="lower right", fontsize=7); arts.append((r, tr, links, grip, txt))
axe.semilogy(t, np.degrees(np.hypot(*runs[names[0]]["e"].T)) + 1e-6, "r", lw=1, label=names[0])
axe.semilogy(t, np.degrees(np.hypot(*runs[names[1]]["e"].T)) + 1e-6, "g", lw=1, label=names[1])
axe.set_ylim(1e-6, 30); axe.set_xlim(0, 16); axe.set_xlabel("t (s)"); axe.set_ylabel("tracking error (deg)"); axe.grid(alpha=.3, which="both"); axe.legend(fontsize=8, ncol=2, loc="upper right")
cur = axe.axvline(0, color="k", lw=1)
fig.suptitle("Robot with gripper, ANFIS IKM  \u2014  Python preview of the Simulink animation", fontsize=12); fig.tight_layout(rect=(0, 0, 1, 0.96))

def upd(n):
    i = idx[n]
    for r, tr, links, grip, txt in arts:
        q = r["q"]; ex_, ey_ = elbow(q[i:i+1]); tx, ty = tip(q[i:i+1]); X, Y = tip(q[:i+1])
        links.set_data([0, ex_[0], tx[0]], [0, ey_[0], ty[0]]); grip.set_data([tx[0]], [ty[0]]); tr.set_data(X, Y)
        e = np.degrees(r["e"][i]); txt.set_text(f"t = {t[i]:5.2f} s\nerror joint 1 = {e[0]:6.2f} deg\nerror joint 2 = {e[1]:6.2f} deg")
    cur.set_xdata([t[i], t[i]]); return []
ani = FuncAnimation(fig, upd, frames=len(idx), blit=False)
ani.save("model_animation.mp4", writer=FFMpegWriter(fps=25, bitrate=2500))
print("ok", len(idx), "frames")
