import numpy as np
from robot_dyn import B, N_FILT, ACT_TAU, plant_params

w = np.logspace(0, 3.5, 4000); s = 1j * w
def loop(K, J, b, tau=ACT_TAU, N=N_FILT, delay=0.0):
    KP, KI, KD = K
    C = KP + KI / s + KD * N * s / (s + N)
    F = 1.0 / (1 + tau * s) ** 2 * np.exp(-s * delay)
    return C * F / (J * s**2 + b * s)

def margins(K, J, b, **kw):
    L = loop(K, J, b, **kw); mag = np.abs(L); ph = np.unwrap(np.angle(L))
    idx = np.where((mag[:-1] > 1) & (mag[1:] <= 1))[0]            # gain crossovers (|L| falls through 1)
    if len(idx) == 0: return np.nan, np.nan, np.nan
    i = idx[-1]; wc = w[i]; pm = (180 + np.degrees(ph[i]) + 180) % 360 - 180   # last crossover = the critical one, PM wrapped to (-180, 180]
    # gain margin: gain increase factor until -180 deg crossing
    j = np.where((ph[:-1] > -np.pi) & (ph[1:] <= -np.pi))[0]
    gm = 1 / mag[j[-1]] if len(j) and w[j[-1]] > wc * 0.5 else np.inf
    return wc, pm, gm

def design(wn, zeta, ti_k, J1, J2):
    out = []
    for J, b in ((J1, B[0]), (J2, B[1])):
        KP = J * wn**2; KD = 2 * zeta * np.sqrt(J * KP) - b; KI = KP * wn / ti_k
        out.append([KP, KI, KD])
    return out

if __name__ == "__main__":
    p = plant_params(); J2 = p['J2']; J1max, J1min = 0.0120, 0.0068
    print('Case 5 gains (the ones that failed):')
    for nm, K, Js, b in (('joint1', [43, 320, 1.4], (J1min, J1max), B[0]), ('joint2', [10.4, 78, 0.34], (J2*0.7, J2*1.3), B[1])):
        for J in Js: print(f'  {nm} J={J:.4f}: wc %.0f rad/s, PM %.1f deg, GM %.2f' % margins(K, J, b))
    print('default gains:')
    for nm, K, Js, b in (('joint1', [1.5, 1.5, 0.25], (J1min, J1max), B[0]), ('joint2', [0.6, 0.6, 0.07], (J2*0.7, J2*1.3), B[1])):
        for J in Js: print(f'  {nm} J={J:.4f}: wc %.0f rad/s, PM %.1f deg, GM %.2f' % margins(K, J, b))
    print('\nsweep (J1 range [0.0068,0.012], J2 +-30 %), design K_P = J wn^2, K_D = 2 zeta wn J - b, K_I = K_P wn / ti_k ; PM = worst case')
    print('  wn zeta ti_k |  PM1  PM2 | wc1 wc2 | GM1  GM2 | PM1 with +2ms delay, PM2')
    for ti_k in (8,):
        for zeta in (1.0, 1.4):
            for wn in (10, 15, 20, 25, 30, 40):
                K = design(wn, zeta, ti_k, J1max, J2)
                m1 = [margins(K[0], J, B[0]) for J in (J1min, J1max)]; m2 = [margins(K[1], J, B[1]) for J in (J2*0.7, J2*1.3)]
                d1 = [margins(K[0], J, B[0], delay=2e-3) for J in (J1min, J1max)]; d2 = [margins(K[1], J, B[1], delay=2e-3) for J in (J2*0.7, J2*1.3)]
                print(f'  {wn:3d} {zeta:4.1f} {ti_k:4d} | {min(m[1] for m in m1):5.1f} {min(m[1] for m in m2):5.1f} | {max(m[0] for m in m1):3.0f} {max(m[0] for m in m2):3.0f} | {min(m[2] for m in m1):4.1f} {min(m[2] for m in m2):4.1f} | {min(m[1] for m in d1):5.1f} {min(m[1] for m in d2):5.1f}   K1={np.round(K[0],2)} K2={np.round(K[1],2)}')
