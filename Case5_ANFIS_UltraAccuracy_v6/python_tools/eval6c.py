import numpy as np, time
from robot_dyn import *
from tune import metrics
from ff_model import ff_series
exec(open('make_v4_media.py').read().split("v3 = simulate")[0].split("from anfis_ik_train")[1].split("\n", 1)[1])
t_ff, tau_ff, *_ = ff_series(SH); ffs = (t_ff, tau_ff)
K = [[1080, 27000, 6.46], [260, 6500, 1.55]]
for lab, kw in (('BDF rtol 1e-4, atol 1e-6, max step 10 ms (Simulink defaults)', dict(method='BDF', rtol=1e-4, atol=1e-6, max_step=0.01)), ('BDF rtol 1e-6, atol 1e-9, max step 5 ms', dict(method='BDF', rtol=1e-6, atol=1e-9, max_step=0.005))):
    t0 = time.time(); r = simulate(K, N=10000, act_tau=5e-5, ikm=ikm, ffs=ffs, **kw); m = metrics(r)
    print(f"{lab:62s}: max e {m['max_e'][0]:.4f}/{m['max_e'][1]:.4f} deg, rms {m['rms_e'][0]:.5f}/{m['rms_e'][1]:.5f}  ({time.time()-t0:.0f}s)", flush=True)
