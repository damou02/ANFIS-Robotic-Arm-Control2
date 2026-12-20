import numpy as np, time
from robot_dyn import *
from tune import metrics
from eval_sets import tip_err
import ff_model as F
from ff_model import *
exec(open('make_v4_media.py').read().split("v3 = simulate")[0].split("from anfis_ik_train")[1].split("\n", 1)[1])
K, N, tau = [[1080, 27000, 6.46], [260, 6500, 1.55]], 10000, 5e-5
t_ff, tau_ff, *_ = ff_series(SH)
def run(lab, ffs, **kw):
    t0 = time.time(); r = simulate(K, N=N, act_tau=tau, ikm=ikm, ffs=ffs, **kw); m = metrics(r)
    print(f"{lab:46s}: " + (f"max {m['max_e'][0]:.4f}/{m['max_e'][1]:.4f} deg" if r['stable'] else 'UNSTABLE') + f"  ({time.time()-t0:.0f}s)", flush=True)
run('FF exact model (aluminium)', (t_ff, tau_ff))
run('FF 20 % too large (model error)', (t_ff, 1.2 * tau_ff))
run('FF 20 % too small (model error)', (t_ff, 0.8 * tau_ff))
run('steel gripper, FF assumes aluminium', (t_ff, tau_ff), material='steel')
run('no FF (v5)', None)
