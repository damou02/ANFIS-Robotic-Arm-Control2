import sys, re, zipfile, numpy as np, xml.etree.ElementTree as ET
from scipy import signal
from emulate_block import P, dsts_of
from ff_model import eval_fcn, ff_series
exec(open('make_v4_media.py').read().split("v3 = simulate")[0].split("from anfis_ik_train")[1].split("\n", 1)[1])      # SH

def check_ports(sysx, label):
    blocks = {b.get('SID'): b for b in sysx.findall('Block')}; used_in = {}; used_out = set()
    for ln in sysx.findall('Line'):
        s_sid, s_port = re.match(r'(.+)#out:(\d+)', P(ln, 'Src')).groups(); assert s_sid in blocks, (label, 'unknown src', s_sid); used_out.add((s_sid, int(s_port)))
        for dd in dsts_of(ln):
            d_sid, d_port = re.match(r'(.+)#in:(\d+)', dd).groups(); assert d_sid in blocks, (label, 'unknown dst', d_sid)
            assert (d_sid, int(d_port)) not in used_in, (label, 'input connected twice', dd); used_in[(d_sid, int(d_port))] = 1
    bad = []
    for sid, b in blocks.items():
        bt = b.get('BlockType'); ports = P(b, 'Ports'); nums = [int(x) for x in re.findall(r'\d+', ports)] if ports else None; nin, nout = ((nums[0], nums[1] if len(nums) > 1 else 0) if nums else ((0, 1) if bt in ('Inport', 'Constant', 'Clock') else ((1, 0) if bt == 'Outport' else (1, 1))))
        if bt == 'Inport': nin, nout = 0, 1
        if bt == 'Outport': nin, nout = 1, 0
        for k in range(1, nin + 1):
            if (sid, k) not in used_in and bt not in ('Reference', 'SubSystem'): bad.append((sid, b.get('Name'), 'in', k))
            if (sid, k) not in used_in and bt in ('SubSystem',) : bad.append((sid, b.get('Name'), 'in', k))
        for k in range(1, nout + 1):
            if (sid, k) not in used_out and bt not in ('Reference',): bad.append((sid, b.get('Name'), 'out unused', k))
    print(f'{label}: {len(blocks)} blocks, {sum(1 for _ in used_in)} connected inputs; unconnected ports:', bad if bad else 'none')

z = zipfile.ZipFile(sys.argv[1]); root = ET.fromstring(z.read('simulink/blockdiagram.xml').decode()); top = root.find('.//System')
check_ports(top, 'top level')
ff = [b for b in top.findall('Block') if b.get('SID') == '58'][0]; fsys = ff.find('System'); check_ports(fsys, 'Feedforward')

# time-domain emulation of the generated Feedforward subsystem
T = 16.0; dt = 1e-4; t = np.arange(0, T + dt, dt)
t_ff, tau_ff, th, v, a = ff_series(SH)
blocks = {b.get('SID'): b for b in fsys.findall('Block')}; src_of = {}
for ln in fsys.findall('Line'):
    s_sid, s_port = re.match(r'(.+)#out:(\d+)', P(ln, 'Src')).groups()
    for dd in dsts_of(ln): d_sid, d_port = re.match(r'(.+)#in:(\d+)', dd).groups(); src_of[(d_sid, int(d_port))] = (s_sid, int(s_port))
inputs = {1: np.zeros_like(t), 2: np.zeros_like(t), 3: th[:, 0], 4: th[:, 1]}            # pid1 = pid2 = 0 -> output = feedforward only
cache = {}
def out(sid):
    if sid in cache: return cache[sid]
    b = blocks[sid]; bt = b.get('BlockType'); ins = lambda n: [out(src_of[(sid, k)][0]) for k in range(1, n + 1)]
    if bt == 'Inport': r = inputs[int(P(b, 'Port', '1'))]
    elif bt == 'Constant': r = float(P(b, 'Value'))
    elif bt == 'Sum':
        sg = P(b, 'Inputs'); xs = ins(len(sg)); r = sum((x if c == '+' else -x) for c, x in zip(sg, xs))
    elif bt == 'TransferFcn':
        nu = [float(x) for x in P(b, 'Numerator').strip('[]').split()]; de = [float(x) for x in P(b, 'Denominator').strip('[]').split()]
        r = signal.lsim(signal.lti(nu, de), ins(1)[0], t)[1]
    elif bt == 'Mux': r = np.stack(ins(int(P(b, 'Inputs'))), axis=0)
    elif bt == 'Fcn': r = eval_fcn(P(b, 'Expr'), ins(1)[0])
    elif bt == 'Outport': r = ins(1)[0]
    else: raise ValueError(bt)
    cache[sid] = r; return r
o = {int(P(b, 'Port', '1')): out(sid) for sid, b in blocks.items() if b.get('BlockType') == 'Outport'}
dif = np.stack([o[1], o[2]], 1) - tau_ff
print('Feedforward block (from the XML) vs reference torque: max difference %.2e N.m, torque peak %.3f / %.3f N.m' % (np.abs(dif).max(), *np.abs(tau_ff).max(0)))
print('torque at t=0 (gravity compensation): %.4f / %.4f N.m' % (o[1][0], o[2][0]))
