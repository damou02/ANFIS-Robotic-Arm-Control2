import numpy as np, time
from robot_dyn import *
from tune import metrics
from eval_sets import tip_err
from ff_model import *
exec(open('make_v4_media.py').read().split("v3 = simulate")[0].split("from anfis_ik_train")[1].split("\n", 1)[1])
t0 = time.time(); t_ff, tau_ff, th, v, a = ff_series(SH); ffs = (t_ff, tau_ff); print('FF series %.1fs; torque peak %.3f / %.3f N.m; peak accel %.1f / %.1f rad/s2' % ((time.time() - t0,) + tuple(np.abs(tau_ff).max(0)) + tuple(np.abs(a).max(0))), flush=True)
sets = {'v3': ([[19.2, 64, 0.842], [4.62, 15.4, 0.201]], 1000, 1e-3), 'v5': ([[1080, 27000, 6.46], [260, 6500, 1.55]], 10000, 5e-5)}
for nm, (K, N, tau) in sets.items():
    t0 = time.time(); r = simulate(K, N=N, act_tau=tau, ikm=ikm, ffs=ffs); m = metrics(r); te = tip_err(r); e = np.degrees(r['e'])
    print(f"{nm} + FF: rms {m['rms_e'][0]:.5f}/{m['rms_e'][1]:.5f} max {m['max_e'][0]:.4f}/{m['max_e'][1]:.4f} deg | tip rms {te[0]:.4f} max {te[1]:.3f} mm | err first 0.5 s {np.abs(e[r['t']<=0.5]).max():.4f} deg | tau pk {m['tau_peak'][0]:.2f}/{m['tau_peak'][1]:.2f} | {time.time()-t0:.0f}s", flush=True)
