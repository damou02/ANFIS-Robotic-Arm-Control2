import numpy as np
from anfis_shared import *
from anfis_ik_train import P, ik, band_points, path_points, SEED

NMF = 8
rng = np.random.default_rng(SEED)
Xtr = np.concatenate([band_points(rng, 3000, 0.12), path_points(150)]); T2 = np.stack(ik(Xtr[:, 0], Xtr[:, 1]), axis=1)
prm = train_shared(Xtr, T2, NMF, iters=40)
cx, sx, cy, sy, pqr = prm
n = NMF
cm = lambda a: a.reshape(n, n, 3).transpose(1, 0, 2).reshape(n * n, 3)          # rule order i*n+j  ->  column-major k = i + n*j
pqr_cm = [cm(p) for p in pqr]
box = (Xtr[:, 0].min(), Xtr[:, 0].max(), Xtr[:, 1].min(), Xtr[:, 1].max())
np.savez("anfis_shared_params.npz", cx=cx, sx=sx, cy=cy, sy=sy, pqr1=pqr_cm[0], pqr2=pqr_cm[1], box=np.array(box))
print("box x [%.4f, %.4f] y [%.4f, %.4f]" % box)

def vec(v, col=True): return "[" + ("; " if col else " ").join(f"{x:.17g}" for x in v) + "]"
def matlab_shared(name):
    L = []
    L.append(f"function [theta1d, theta2d] = {name}(xd, yd)")
    L.append("% IKM replaced by an ANFIS (Adaptive Neuro-Fuzzy Inference System): ONE network, 2 inputs (xd, yd in units of L), 2 outputs (theta1d, theta2d in rad).")
    L.append(f"% {n} Gaussian membership functions per input, {n*n} rules (grid partition), first-order Sugeno consequents p*x + q*y + r for each output.")
    L.append("% Same 5 layers as the block ANFIS of the model. Valid near the path P1-P2-P3 (inputs are limited to the training box).")
    L.append(f"    x = min(max(xd, {box[0]:.17g}), {box[1]:.17g});")
    L.append(f"    y = min(max(yd, {box[2]:.17g}), {box[3]:.17g});")
    L.append(f"    cx = {vec(cx)};  sx = {vec(sx)};      % centres and widths of the MFs of x ({n}x1)")
    L.append(f"    cy = {vec(cy)};  sy = {vec(sy)};      % centres and widths of the MFs of y ({n}x1)")
    L.append("    mx = exp(-(x - cx).^2 ./ (2*sx.^2));      % layer 1: fuzzification")
    L.append("    my = exp(-(y - cy).^2 ./ (2*sy.^2));")
    L.append("    W  = mx * my.';                           % layer 2: rule strengths w(i,j) = mx(i)*my(j)")
    L.append("    w  = W(:);                                %         rule k = i + n*(j-1)")
    L.append("    wbar = w / max(sum(w), realmin);          % layer 3: normalisation")
    for k in (1, 2):
        L.append(f"    P{k} = {vec(pqr_cm[k-1][:, 0])};")
        L.append(f"    Q{k} = {vec(pqr_cm[k-1][:, 1])};")
        L.append(f"    R{k} = {vec(pqr_cm[k-1][:, 2])};")
    L.append("    theta1d = sum(wbar .* (P1*x + Q1*y + R1));   % layers 4 and 5: consequents, then the sum")
    L.append("    theta2d = sum(wbar .* (P2*x + Q2*y + R2));")
    L.append("end")
    return "\n".join(L) + "\n"
open("inverse_kinematics_shared.m", "w", newline="\n").write(matlab_shared("inverse_kinematics"))
open("anfis_ik_shared_check.m", "w", newline="\n").write(matlab_shared("anfis_ik_shared_check"))

# numeric check of the python evaluation on the trajectory
from anfis_ik_train import desired_trajectory
t = np.arange(0, 16 + 1e-9, 0.005); xd, yd = desired_trajectory(t); Q = np.column_stack([xd, yd])
a = np.stack(ik(xd, yd), axis=1); b = eval_shared(Q, (cx, sx, cy, sy, pqr))
print("trajectory error (python): max %.2e / %.2e deg" % tuple(np.degrees(np.abs(b - a)).max(0)))
