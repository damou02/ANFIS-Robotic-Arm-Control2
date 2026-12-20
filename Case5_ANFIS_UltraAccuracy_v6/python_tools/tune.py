import numpy as np, itertools
from robot_dyn import *

def metrics(r):
    t, e, q, thd, tau = r['t'], np.degrees(r['e']), np.degrees(r['q']), np.degrees(r['thd']), r['tau']
    out = {}
    # overshoot per move: segments start at 4, 8, 12 s (move lasts 0.3 s); overshoot = excursion past the final value, % of the step
    os_ = []
    for k0 in (4.0, 8.0, 12.0):
        m = (t >= k0) & (t < k0 + 4.0)
        for j in (0, 1):
            th0 = thd[np.searchsorted(t, k0 - 0.01), j]; thf = thd[np.searchsorted(t, k0 + 3.9), j]
            step = thf - th0
            seg = q[m, j]
            ex = (seg - thf) * np.sign(step); ex = ex.max()
            # the desired path itself can overshoot the final value (IKM on a straight line): measure the error to the desired curve too
            os_.append((j + 1, k0, max(ex, 0), 100 * max(ex, 0) / abs(step)))
    out['overshoot'] = os_
    out['max_os_deg'] = max(o[2] for o in os_)
    out['rms_e'] = np.sqrt(np.mean(e[t > 0.5] ** 2, axis=0))             # per joint, from 0.5 s (initial sag excluded)
    out['max_e'] = np.abs(e[t > 0.5]).max(axis=0)
    out['ss_e'] = [np.abs(e[np.searchsorted(t, tt)]) for tt in (3.9, 7.9, 11.9, 15.9)]
    out['tau_peak'] = np.abs(tau).max(axis=0)
    out['e0_max'] = np.abs(e[t <= 0.5]).max(axis=0)
    # settling time after each move: last time |e| > 0.1 deg
    st = []
    for k0 in (4.0, 8.0, 12.0):
        m = (t >= k0) & (t < k0 + 4.0)
        bad = np.where((np.abs(e[m]) > 0.1).any(axis=1))[0]
        st.append(t[m][bad[-1]] - k0 if len(bad) else 0.0)
    out['settle'] = st
    return out

def gains_design(wn, zeta=1.0, ti_k=8.0, J1=None, J2=None):
    p = plant_params()
    J2 = J2 or p['J2']
    J1 = J1 or 0.0
    out = []
    for J, b in ((J1, B[0]), (J2, B[1])):
        KP = J * wn**2; KD = 2 * zeta * np.sqrt(J * KP) - b; KI = KP * wn / ti_k
        out.append([KP, KI, KD])
    return out

if __name__ == "__main__":
    p = plant_params()
    # inertia seen by joint 1 along the path
    th = np.linspace(0, 1, 200)
    from anfis_ik_train import path_points
    Qp = path_points(100); a, b = ik(Qp[:, 0], Qp[:, 1])
    M11 = p['I1'] + p['m1']*p['lc1']**2 + p['I2p'] + p['m2c']*(L1**2 + p['lc2']**2 + 2*L1*p['lc2']*np.cos(b))
    print('M11 along path: min %.4f mean %.4f max %.4f ; J2 %.4f' % (M11.min(), M11.mean(), M11.max(), p['J2']))
    J1 = M11.max()
    cands = {'default (TP)': [[1.5,1.5,0.25],[0.6,0.6,0.07]], 'Q5(b) retune': [[2.5,2.5,0.5],[1.0,1.0,0.14]]}
    for wn in (20, 30, 40, 60, 80):
        cands[f'wn={wn}'] = gains_design(wn, J1=J1)
    print(f"{'set':14s} {'gains j1 (P I D)':>22s} {'gains j2':>22s} | maxOS deg | rms e (j1,j2) deg | max e | ss e@3.9 | settle s | tau peak")
    for name, K in cands.items():
        r = simulate(K); m = metrics(r)
        print(f"{name:14s} {str(np.round(K[0],3)):>22s} {str(np.round(K[1],3)):>22s} | {m['max_os_deg']:6.2f} | {m['rms_e'][0]:.3f} {m['rms_e'][1]:.3f} | {m['max_e'][0]:.2f} {m['max_e'][1]:.2f} | {m['ss_e'][0][0]:.1e} {m['ss_e'][0][1]:.1e} | {np.max(m['settle']):.2f} | {m['tau_peak'][0]:.2f} {m['tau_peak'][1]:.2f}")
