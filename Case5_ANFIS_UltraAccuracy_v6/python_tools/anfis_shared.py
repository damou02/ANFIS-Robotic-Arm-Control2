"""ANFIS with ONE shared premise part (membership functions + rules) and TWO outputs (theta1, theta2) - as in the block diagram of the 2-DOF arm."""
import numpy as np
from scipy.optimize import least_squares
from anfis_ik_train import ik, band_points, path_points, layer12, design, P, SEED

def train_shared(Q, T2, nmf, iters=40, rcond=1e-10):
    lo, hi = Q.min(0), Q.max(0)
    th0 = np.concatenate([np.linspace(lo[0], hi[0], nmf), np.linspace(lo[1], hi[1], nmf),
                          np.full(nmf, (hi[0]-lo[0])/(nmf-1)/1.6), np.full(nmf, (hi[1]-lo[1])/(nmf-1)/1.6)])
    unpack = lambda th: (th[:nmf], np.abs(th[2*nmf:3*nmf]) + 1e-3, th[nmf:2*nmf], np.abs(th[3*nmf:]) + 1e-3)
    def lse(th):                                           # forward pass: p, q, r of BOTH outputs, one least-squares solve
        cx, sx, cy, sy = unpack(th); A = design(Q, layer12(Q, cx, sx, cy, sy))
        return A, np.linalg.lstsq(A, T2, rcond=rcond)[0]
    def resid(th):
        A, C = lse(th); return (A @ C - T2).ravel()
    sol = least_squares(resid, th0, max_nfev=iters)          # backward pass: c, sigma
    A, C = lse(sol.x); cx, sx, cy, sy = unpack(sol.x); n2 = nmf * nmf
    pqr = [np.stack([C[:n2, k], C[n2:2*n2, k], C[2*n2:, k]], axis=1) for k in (0, 1)]   # rule order k = i*n + j (j fastest)
    return cx, sx, cy, sy, pqr

def eval_shared(Q, prm):
    cx, sx, cy, sy, pqr = prm
    w = layer12(Q, cx, sx, cy, sy); wb = w / np.maximum(w.sum(1, keepdims=True), 1e-300)
    return np.stack([(wb * (pqr[k][:, 0] * Q[:, 0:1] + pqr[k][:, 1] * Q[:, 1:2] + pqr[k][:, 2])).sum(1) for k in (0, 1)], axis=1)

if __name__ == "__main__":
    import time, sys
    rng = np.random.default_rng(SEED)
    Xtr = np.concatenate([band_points(rng, 3000, 0.12), path_points(150)]); T2 = np.stack(ik(Xtr[:, 0], Xtr[:, 1]), axis=1)
    Xte = band_points(np.random.default_rng(SEED + 98), 8000, 0.12); Te = np.stack(ik(Xte[:, 0], Xte[:, 1]), axis=1)
    pp = path_points(600); Tp = np.stack(ik(pp[:, 0], pp[:, 1]), axis=1)
    for nmf in (6, 7, 8):
        t0 = time.time(); prm = train_shared(Xtr, T2, nmf)
        e_te = np.degrees(eval_shared(Xte, prm) - Te); e_pp = np.degrees(eval_shared(pp, prm) - Tp)
        print(f"n={nmf} ({nmf**2} rules, 2 outputs) {time.time()-t0:.0f}s | band RMSE {np.sqrt((e_te**2).mean(0))} max {np.abs(e_te).max(0)} | path max {np.abs(e_pp).max(0)} deg | max|pqr| {max(np.abs(p).max() for p in prm[4]):.0f}", flush=True)
