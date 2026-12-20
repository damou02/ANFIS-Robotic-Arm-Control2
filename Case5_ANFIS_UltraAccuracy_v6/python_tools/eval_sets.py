import numpy as np, sys
from robot_dyn import *
from margins import design
from tune import metrics
p = plant_params(); J2 = p['J2']; J1max = 0.0120
def rnd(K): return [[float(f'{x:.3g}') for x in row] for row in K]
def tip_err(r):
    q, qd, t = r['q'], r['thd'], r['t']; m = t > 0.5
    x = np.cos(q[:,0]) + np.cos(q[:,0]+q[:,1]); y = np.sin(q[:,0]) + np.sin(q[:,0]+q[:,1])
    xd = np.cos(qd[:,0]) + np.cos(qd[:,0]+qd[:,1]); yd = np.sin(qd[:,0]) + np.sin(qd[:,0]+qd[:,1])
    d = 170 * np.hypot(x - xd, y - yd)[m]; return np.sqrt(np.mean(d**2)), d.max()
if __name__ == '__main__':
    cands = {'A N=100 wn=20': (100, 20), 'B N=300 wn=30': (300, 30), 'C N=300 wn=40': (300, 40), 'D N=1000 wn=40': (1000, 40)}
    for name, (N, wn) in cands.items():
        K = rnd(design(wn, 1.0, 8, J1max, J2))
        r = simulate(K, N=N)
        if not r['stable']: print(name, K, 'UNSTABLE'); continue
        m = metrics(r); te = tip_err(r)
        line = f"{name:16s} P/I/D j1 {K[0]} j2 {K[1]} | rms e {m['rms_e'][0]:.3f}/{m['rms_e'][1]:.3f} max e {m['max_e'][0]:.2f}/{m['max_e'][1]:.2f} deg | tip rms {te[0]:.2f} max {te[1]:.1f} mm | settle<0.1deg {np.max(m['settle']):.2f}s | tau pk {m['tau_peak'][0]:.2f}/{m['tau_peak'][1]:.2f}"
        print(line, flush=True)
        rob = []
        for lab, kw, sc in (('gains x1.3', {}, 1.3), ('gains x0.7', {}, 0.7), ('actuator lag 3 ms', dict(act_tau=3e-3), 1.0), ('steel gripper', dict(material='steel'), 1.0), ('Al + lag 2 ms', dict(act_tau=2e-3), 1.0)):
            rr = simulate([[k * sc for k in row] for row in K], N=N, **kw)
            rob.append(f"{lab}: " + (f"max e {np.degrees(np.abs(rr['e']).max()):.1f} deg" if rr['stable'] else 'UNSTABLE'))
        print('      robustness -> ' + ' | '.join(rob), flush=True)
