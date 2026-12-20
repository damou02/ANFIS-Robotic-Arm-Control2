"""
anfis_ik_train.py  -  trains the ANFIS that replaces the IKM of the robot arm and writes the MATLAB code.

ANFIS = Adaptive-Network-based Fuzzy Inference System (Jang, 1993): a first-order Sugeno fuzzy system
written as a 5-layer neural network.  One ANFIS per joint, inputs (xd, yd) in units of L, output theta (rad).

  layer 1  membership degrees   mu_Ai(x) = exp(-(x-c_i)^2 / (2 s_i^2)),  mu_Bj(y) = exp(-(y-c_j)^2 / (2 s_j^2))
  layer 2  rule strength        w_k = mu_Ai(x) * mu_Bj(y)                       (k = 1..n^2, grid partition)
  layer 3  normalisation        wbar_k = w_k / sum(w)
  layer 4  Sugeno consequent    wbar_k * (p_k x + q_k y + r_k)
  layer 5  output               theta = sum_k wbar_k (p_k x + q_k y + r_k)

Hybrid learning (as in MATLAB anfis):
  forward pass  : premise parameters (c, s) fixed -> p, q, r by least squares  (theta is linear in p, q, r)
  backward pass : p, q, r fixed -> c, s improved to reduce the error (here Levenberg-Marquardt/trust-region
                  instead of plain gradient descent: converges in a few iterations)

Run:  python anfis_ik_train.py          (numpy, scipy, matplotlib)
Out : inverse_kinematics_block.m  (code pasted in the MATLAB Function block of the model)
      anfis_ik.m                  (same code as a stand-alone function, to test in MATLAB)
      anfis_vs_ikm.png, anfis_error_table.txt
If you change P1, P2, P3 in Desired_Trajectory.m, change P below and run again.
"""
import numpy as np
from scipy.optimize import least_squares
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt

# ------------------------------------------------------------------ settings
P      = np.array([[0.3, -1.7], [1.2, -1.0], [0.6, -1.0]])   # P1 P2 P3  (same as Desired_Trajectory.m)
NMF    = 7          # membership functions per input  -> NMF^2 = 49 rules per joint
MARGIN = 0.12       # half-width of the training band around the path (units of L)
NRAND  = 3000       # random training points in the band (+ 150 points on each segment)
LMM    = 170.0      # L1 = L2 = 0.17 m : used only to give the tip errors in mm
SEED   = 1

# ------------------------------------------------------------------ reference IKM / FKM (same equations as the blocks)
def ik(x, y):
    t2 = np.arccos((x**2 + y**2 - 2.0) / 2.0)
    t1 = np.arctan(y / x) - np.arctan(np.sin(t2) / (1.0 + np.cos(t2)))
    return t1, t2

def fk(q1, q2):
    return np.cos(q1) + np.cos(q1 + q2), np.sin(q1) + np.sin(q1 + q2)

def desired_trajectory(u):                      # python copy of Desired_Trajectory.m
    Th, Tm = 4.0, 0.3
    xs, ys = np.empty(len(u)), np.empty(len(u))
    for n, ui in enumerate(u):
        k = int(np.floor(ui / Th)); ts = ui - k * Th
        i1, i0 = k % 3, (k - 1) % 3
        if k == 0 or ts >= Tm: s = 1.0
        else:
            tau = ts / Tm; s = 10*tau**3 - 15*tau**4 + 6*tau**5
        xs[n] = P[i0, 0] + s * (P[i1, 0] - P[i0, 0]); ys[n] = P[i0, 1] + s * (P[i1, 1] - P[i0, 1])
    return xs, ys

# ------------------------------------------------------------------ data
def seg_dist(Q, a, b):
    ab = b - a; t = np.clip(((Q - a) @ ab) / (ab @ ab), 0, 1)
    return np.linalg.norm(Q - (a + t[:, None] * ab), axis=1)

def path_dist(Q):
    return np.min([seg_dist(Q, P[i], P[(i + 1) % 3]) for i in range(3)], axis=0)

def path_points(n):
    s = np.linspace(0, 1, n)[:, None]
    return np.concatenate([P[i] + s * (P[(i + 1) % 3] - P[i]) for i in range(3)])

def band_points(rng, n, margin):                # random points near the path, reachable (r < 2) and x > 0
    lo, hi, out = P.min(0) - margin, P.max(0) + margin, []
    while sum(len(o) for o in out) < n:
        Q = rng.uniform(lo, hi, size=(20000, 2)); r = np.hypot(Q[:, 0], Q[:, 1])
        out.append(Q[(path_dist(Q) <= margin) & (r < 1.95) & (Q[:, 0] > 0.05)])
    return np.concatenate(out)[:n]

# ------------------------------------------------------------------ ANFIS
def layer12(Q, cx, sx, cy, sy):
    mx = np.exp(-(Q[:, 0:1] - cx[None])**2 / (2 * sx[None]**2))             # layer 1
    my = np.exp(-(Q[:, 1:2] - cy[None])**2 / (2 * sy[None]**2))
    return (mx[:, :, None] * my[:, None, :]).reshape(len(Q), -1)            # layer 2, rule k = i*n + j

def design(Q, w):
    wb = w / np.maximum(w.sum(1, keepdims=True), 1e-300)                    # layer 3
    return np.concatenate([wb * Q[:, 0:1], wb * Q[:, 1:2], wb], axis=1)     # layer 4 (linear in p, q, r)

def anfis_eval(Q, prm):
    cx, sx, cy, sy, pqr = prm
    return design(Q, layer12(Q, cx, sx, cy, sy)) @ np.concatenate([pqr[:, 0], pqr[:, 1], pqr[:, 2]])   # layer 5

def train(Q, T, nmf, iters=30):
    lo, hi = Q.min(0), Q.max(0)
    th0 = np.concatenate([np.linspace(lo[0], hi[0], nmf), np.linspace(lo[1], hi[1], nmf),
                          np.full(nmf, (hi[0]-lo[0])/(nmf-1)/1.6), np.full(nmf, (hi[1]-lo[1])/(nmf-1)/1.6)])
    unpack = lambda th: (th[:nmf], np.abs(th[2*nmf:3*nmf]) + 1e-3, th[nmf:2*nmf], np.abs(th[3*nmf:]) + 1e-3)
    def lse(th):                                                             # forward pass: p, q, r by least squares
        cx, sx, cy, sy = unpack(th); A = design(Q, layer12(Q, cx, sx, cy, sy))
        return A, np.linalg.lstsq(A, T, rcond=1e-10)[0]
    def resid(th):
        A, coef = lse(th); return A @ coef - T
    sol = least_squares(resid, th0, max_nfev=iters)                          # backward pass: c, s
    A, coef = lse(sol.x); cx, sx, cy, sy = unpack(sol.x); n2 = nmf * nmf
    return (cx, sx, cy, sy, np.stack([coef[:n2], coef[n2:2*n2], coef[2*n2:]], axis=1))

# ------------------------------------------------------------------ MATLAB code generator
def vec(v):  return "[" + " ".join(f"{x:.17g}" for x in v) + "]"
def mat(M):  return "[\n" + "\n".join("        " + " ".join(f"{x:.17g}" for x in row) + ";" for row in M) + "\n    ]"

def matlab_code(name, prm1, prm2, box):
    (xlo, xhi), (ylo, yhi) = box
    body = f"""function [theta1d, theta2d] = {name}(xd, yd)
% IKM replaced by two ANFIS (Adaptive Neuro-Fuzzy Inference System), one per joint.
% Inputs : (xd, yd) desired tip position in units of L (L1 = L2 = 1).   Outputs: theta1d, theta2d in rad.
% Each ANFIS = first-order Sugeno fuzzy system with {len(prm1[0])} Gaussian membership functions per input
% ({len(prm1[0])**2} rules, grid partition), trained by hybrid learning (least squares + gradient) on the exact IKM.
% Valid in the training band around the path P1-P2-P3 (inputs are clamped to the training box).
    x = min(max(xd, {xlo:.17g}), {xhi:.17g});
    y = min(max(yd, {ylo:.17g}), {yhi:.17g});

    % ---------------- ANFIS 1 : theta1d ----------------
    cx = {vec(prm1[0])};
    sx = {vec(prm1[1])};
    cy = {vec(prm1[2])};
    sy = {vec(prm1[3])};
    pqr = {mat(prm1[4])};
    theta1d = anfis_eval(x, y, cx, sx, cy, sy, pqr);

    % ---------------- ANFIS 2 : theta2d ----------------
    cx = {vec(prm2[0])};
    sx = {vec(prm2[1])};
    cy = {vec(prm2[2])};
    sy = {vec(prm2[3])};
    pqr = {mat(prm2[4])};
    theta2d = anfis_eval(x, y, cx, sx, cy, sy, pqr);
end

function out = anfis_eval(x, y, cx, sx, cy, sy, pqr)
% the 5 layers of the ANFIS
    n  = numel(cx);
    mx = exp(-(x - cx).^2 ./ (2*sx.^2));             % layer 1: membership degrees of x
    my = exp(-(y - cy).^2 ./ (2*sy.^2));             %          membership degrees of y
    w  = zeros(n*n, 1);
    k  = 0;
    for i = 1:n
        for j = 1:n
            k    = k + 1;
            w(k) = mx(i) * my(j);                    % layer 2: firing strength of rule k (product)
        end
    end
    wbar = w / max(sum(w), realmin);                 % layer 3: normalised firing strengths
    f    = pqr(:,1)*x + pqr(:,2)*y + pqr(:,3);       % layer 4: linear consequents  p x + q y + r
    out  = sum(wbar .* f);                           % layer 5: output
end
"""
    return body

# ------------------------------------------------------------------ main
if __name__ == "__main__":
    rng = np.random.default_rng(SEED)
    Xtr = np.concatenate([band_points(rng, NRAND, MARGIN), path_points(150)])
    Xte = band_points(np.random.default_rng(SEED + 98), 8000, MARGIN)            # held-out points
    box = ((Xtr[:, 0].min(), Xtr[:, 0].max()), (Xtr[:, 1].min(), Xtr[:, 1].max()))
    T1, T2 = ik(Xtr[:, 0], Xtr[:, 1])
    prm1, prm2 = train(Xtr, T1, NMF), train(Xtr, T2, NMF)

    lines = []
    def out(s=""): print(s); lines.append(s)
    out(f"ANFIS: {NMF} Gaussian MFs per input, {NMF**2} rules per joint, {len(Xtr)} training points")
    te1, te2 = ik(Xte[:, 0], Xte[:, 1])
    for k, (prm, ref) in enumerate(((prm1, te1), (prm2, te2)), 1):
        e = np.degrees(anfis_eval(Xte, prm) - ref)
        out(f"held-out band, theta{k}: RMSE {np.sqrt(np.mean(e**2)):.2e} deg, max {np.abs(e).max():.2e} deg")

    t = np.arange(0, 16 + 1e-9, 0.005)
    xd, yd = desired_trajectory(t); Q = np.column_stack([xd, yd])
    a1, a2 = ik(xd, yd); b1, b2 = anfis_eval(Q, prm1), anfis_eval(Q, prm2)
    xa, ya = fk(a1, a2); xb, yb = fk(b1, b2)
    rows = [("theta1 (deg)", np.degrees(b1 - a1)), ("theta2 (deg)", np.degrees(b2 - a2)),
            ("x of the tip (mm)", LMM * (xb - xa)), ("y of the tip (mm)", LMM * (yb - ya)),
            ("orientation theta1+theta2 (deg)", np.degrees((b1 + b2) - (a1 + a2)))]
    out(f"\nTrajectory 0-16 s (Desired_Trajectory.m), error = ANFIS - IKM")
    out(f"{'':34s}{'RMSE':>12s}{'max |e|':>12s}{'mean |e|':>12s}")
    for name, e in rows:
        out(f"{name:34s}{np.sqrt(np.mean(e**2)):12.3e}{np.abs(e).max():12.3e}{np.abs(e).mean():12.3e}")
    out("\nAt the three positions held by the robot:")
    for i in range(3):
        q1, q2 = ik(P[i, 0], P[i, 1]); Qi = P[i:i+1]
        c1, c2 = anfis_eval(Qi, prm1)[0], anfis_eval(Qi, prm2)[0]
        out(f"P{i+1}: IKM ({np.degrees(q1):9.4f}, {np.degrees(q2):9.4f}) deg | ANFIS ({np.degrees(c1):9.4f}, {np.degrees(c2):9.4f}) deg"
            f" | diff ({np.degrees(c1-q1):+.1e}, {np.degrees(c2-q2):+.1e}) deg")
    open("anfis_error_table.txt", "w").write("\n".join(lines) + "\n")

    open("inverse_kinematics_block.m", "w", newline="\n").write(matlab_code("inverse_kinematics", prm1, prm2, box))
    open("anfis_ik.m", "w", newline="\n").write(matlab_code("anfis_ik", prm1, prm2, box))
    np.savez("anfis_ik_params.npz", **{f"{n}{k}": v for k, p in ((1, prm1), (2, prm2)) for n, v in zip(("cx", "sx", "cy", "sy", "pqr"), p)})

    fig, ax = plt.subplots(3, 1, figsize=(9, 9), sharex=True)
    ax[0].plot(t, np.degrees(a1), "b-", t, np.degrees(b1), "r--", t, np.degrees(a2), "k-", t, np.degrees(b2), "g--", lw=1.3)
    ax[0].set_ylabel("angle (deg)"); ax[0].set_title("Desired angles: IKM (solid) and ANFIS (dashed)")
    ax[0].legend([r"$\theta_1$ IKM", r"$\theta_1$ ANFIS", r"$\theta_2$ IKM", r"$\theta_2$ ANFIS"], ncol=4, fontsize=8); ax[0].grid(alpha=.3)
    ax[1].plot(t, np.degrees(b1 - a1), "r", t, np.degrees(b2 - a2), "g"); ax[1].set_ylabel("angle error (deg)"); ax[1].legend([r"$\theta_1$", r"$\theta_2$"]); ax[1].grid(alpha=.3)
    ax[2].plot(t, LMM * (xb - xa), "r", t, LMM * (yb - ya), "g"); ax[2].set_ylabel("tip error (mm)"); ax[2].set_xlabel("t (s)"); ax[2].legend(["x", "y"]); ax[2].grid(alpha=.3)
    fig.tight_layout(); fig.savefig("anfis_vs_ikm.png", dpi=150)
