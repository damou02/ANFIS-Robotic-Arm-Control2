"""Mini Simulink interpreter: runs the generated block XML numerically (2-D signal semantics) to check wiring, signal sizes and result."""
import re, numpy as np, xml.etree.ElementTree as ET

def parse_val(s):
    s = s.strip()
    if not s.startswith('['): return np.array([[float(s)]])
    body = s.strip('[]'); rows = [r for r in body.split(';')]
    return np.array([[float(x) for x in r.split()] for r in rows])
def P(b, name, default=None):
    for p in b.findall('P'):
        if p.get('Name') == name: return p.text
    return default
def dsts_of(line):
    out = [P(line, 'Dst')] if P(line, 'Dst') else []
    for br in line.findall('Branch'): out += dsts_of(br)
    return out
def ew(arrs):
    shp = [a.shape for a in arrs if a.shape != (1, 1)]
    assert len(set(shp)) <= 1, f"element-wise shape mismatch {shp}"
    return shp[0] if shp else (1, 1)

def run_system(sysx, inputs, path=''):
    blocks = {b.get('SID'): b for b in sysx.findall('Block')}
    src_of = {}
    for ln in sysx.findall('Line'):
        s_sid, s_port = re.match(r'(.+)#out:(\d+)', P(ln, 'Src')).groups()
        for d in dsts_of(ln):
            d_sid, d_port = re.match(r'(.+)#in:(\d+)', d).groups(); assert (d_sid, int(d_port)) not in src_of; src_of[(d_sid, int(d_port))] = (s_sid, int(s_port))
    cache = {}
    def get_in(sid, port):
        assert (sid, port) in src_of, f"unconnected input {sid} in{port}"
        s_sid, s_port = src_of[(sid, port)]; return outputs(s_sid)[s_port - 1]
    def outputs(sid):
        if sid in cache: return cache[sid]
        b = blocks[sid]; bt = b.get('BlockType'); name = b.get('Name')
        nin = int(re.match(r'\[(\d+),', P(b, 'Ports')).group(1)) if P(b, 'Ports') else 1
        if bt == 'Inport': res = [inputs[int(P(b, 'Port', '1')) - 1]]
        elif bt == 'Saturate': u = get_in(sid, 1); res = [np.clip(u, float(P(b, 'LowerLimit')), float(P(b, 'UpperLimit')))]
        elif bt == 'Constant': res = [parse_val(P(b, 'Value'))]; assert P(b, 'VectorParams1D') == 'off'
        elif bt == 'Math':
            u = get_in(sid, 1); op = P(b, 'Operator'); res = [{'square': lambda a: a * a, 'exp': np.exp}[op](u)]
        elif bt == 'Gain':
            K = parse_val(P(b, 'Gain')); u = get_in(sid, 1); m = P(b, 'Multiplication')
            if m == 'Element-wise(K.*u)': ew([K, u]); res = [K * u]
            elif m == 'Matrix(K*u)': assert K.shape[1] == u.shape[0], (name, K.shape, u.shape); res = [K @ u]
            elif m == 'Matrix(u*K)': assert u.shape[1] == K.shape[0], (name, u.shape, K.shape); res = [u @ K]
            else: raise ValueError(m)
        elif bt == 'Sum':
            signs = P(b, 'Inputs').replace('|', ''); ins = [get_in(sid, k + 1) for k in range(len(signs))]
            if len(signs) == 1: res = [np.array([[ins[0].sum()]])]
            else:
                shp = ew(ins); acc = np.zeros(shp)
                for sg, a in zip(signs, ins): acc = acc + (a if sg == '+' else -a)
                res = [acc]
        elif bt == 'Product':
            inputs_p = P(b, 'Inputs'); m = P(b, 'Multiplication'); n_in = int(inputs_p) if inputs_p.isdigit() else len(inputs_p)
            ins = [get_in(sid, k + 1) for k in range(n_in)]
            if m == 'Matrix(*)':
                acc = ins[0]
                for a in ins[1:]: assert acc.shape[1] == a.shape[0], (name, acc.shape, a.shape); acc = acc @ a
                res = [acc]
            else:
                ops = inputs_p if not inputs_p.isdigit() else '*' * n_in; ew(ins); acc = np.ones(ew(ins))
                for o, a in zip(ops, ins): acc = acc * a if o == '*' else acc / a
                res = [acc]
        elif bt == 'Reshape': u = get_in(sid, 1); assert P(b, 'OutputDimensionality') == 'Column vector (2-D)'; res = [u.reshape(-1, 1, order='F')]
        elif bt == 'SubSystem':
            ins = [get_in(sid, k + 1) for k in range(nin)]; res = run_system(b.find('System'), ins, path + '/' + name)
        else: raise ValueError(bt)
        cache[sid] = res; return res
    outs = {}
    for sid, b in blocks.items():
        if b.get('BlockType') == 'Outport': outs[int(P(b, 'Port', '1'))] = get_in(sid, 1)
    return [outs[k] for k in sorted(outs)]

if __name__ == "__main__":
    import sys
    from anfis_ik_train import ik, desired_trajectory
    root = ET.fromstring(open(sys.argv[1] if len(sys.argv) > 1 else 'anfis_block.xml').read())
    sysx = root.find('System'); assert P(root, 'Ports') == '[2, 2]'
    t = np.arange(0, 16 + 1e-9, 0.01); xd, yd = desired_trajectory(t)
    a = np.stack(ik(xd, yd), axis=1); b = np.zeros_like(a)
    for i in range(len(t)):
        o = run_system(sysx, [np.array([[xd[i]]]), np.array([[yd[i]]])])
        assert all(x.shape == (1, 1) for x in o), [x.shape for x in o]
        b[i] = [o[0][0, 0], o[1][0, 0]]
    print('block diagram vs exact IKM on the trajectory: max |e| = %.2e deg / %.2e deg' % tuple(np.degrees(np.abs(b - a)).max(0)))
    o = run_system(sysx, [np.array([[5.0]]), np.array([[-5.0]])]); print('far point (clamped):', o[0][0, 0], o[1][0, 0])
