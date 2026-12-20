"""v6 = v5 + feedforward torque block between the two PID controllers and the robot (new block 'Feedforward', standard blocks only)."""
import re, sys, zipfile, xml.dom.minidom, numpy as np
from xml.sax.saxutils import escape
from build_anfis_block import System, num, summ, const
from ff_model import ff_constants, ff_expressions, anfis_vec, TAU_D

SRC, DST = sys.argv[1], sys.argv[2]
OLD, NEW = 'Case5_ANFIS_MaxAccuracy_v5', 'Case5_ANFIS_UltraAccuracy_v6'
d = np.load("anfis_shared_params.npz"); SH = {k: d[k] for k in ("cx", "sx", "cy", "sy", "pqr1", "pqr2")}
th0 = anfis_vec(np.array([0.3]), np.array([-1.7]), SH)[0]                       # ANFIS output at P1 = value of the desired angles during the first 4 s
e1, e2 = ff_expressions(ff_constants())

def mux(s, name, pos, n): return s.block("Mux", name, pos, [("Inputs", str(n)), ("DisplayOption", "bar")], ports=(n, 1))
def fcn(s, name, pos, expr): return s.block("Fcn", name, pos, [("Expr", expr)])
def tf(s, name, pos, nu, de): return s.block("TransferFcn", name, pos, [("Numerator", nu), ("Denominator", de)])

def build_ff(sid="58", depth=4):
    S = System(sid, (80, 80, 1100, 480), depth)
    p1 = S.inport("pid1", 1, (600, 60, 630, 74)); p2 = S.inport("pid2", 2, (600, 330, 630, 344))
    t1 = S.inport("th1d", 3, (30, 100, 60, 114)); t2 = S.inport("th2d", 4, (30, 250, 60, 264))
    tau = TAU_D; d1n, d1d = "[1 0]", f"[{tau:g} 1]"; d2n, d2d = "[1 0 0]", f"[{tau**2:g} {2*tau:g} 1]"
    res = {}
    for j, (tj, y0, ci) in enumerate(((t1, 70, 0), (t2, 220, 1)), start=1):
        c = const(S, f"start of th{j}d", (80, y0 + 55, 150, y0 + 75), num(th0[ci])); sm = summ(S, f"th{j}d minus start", (170, y0 + 20, 195, y0 + 60), "+-")
        a = tf(S, f"d/dt of th{j}d", (250, y0 - 10, 340, y0 + 20), d1n, d1d); b = tf(S, f"d2/dt2 of th{j}d", (250, y0 + 55, 340, y0 + 85), d2n, d2d)
        S.line(f"{c}#out:1", [f"{sm}#in:2"]); S.line(f"{sm}#out:1", [f"{a}#in:1", f"{b}#in:1"]); res[j] = (a, b, sm)
    mx = mux(S, "th, dth, d2th", (430, 60, 436, 330), 6)
    f1 = fcn(S, "tau_ff joint 1", (500, 120, 590, 150), e1); f2 = fcn(S, "tau_ff joint 2", (500, 250, 590, 280), e2)
    s1 = summ(S, "torque 1 = PID + FF", (700, 105, 725, 145), "++"); s2 = summ(S, "torque 2 = PID + FF", (700, 235, 725, 275), "++")
    o1 = S.outport("torque1", 1, (790, 118, 820, 132)); o2 = S.outport("torque2", 2, (790, 248, 820, 262))
    S.line(f"{t1}#out:1", [f"{res[1][2]}#in:1", f"{mx}#in:1"]); S.line(f"{t2}#out:1", [f"{res[2][2]}#in:1", f"{mx}#in:2"])
    S.line(f"{res[1][0]}#out:1", [f"{mx}#in:3"]); S.line(f"{res[2][0]}#out:1", [f"{mx}#in:4"]); S.line(f"{res[1][1]}#out:1", [f"{mx}#in:5"]); S.line(f"{res[2][1]}#out:1", [f"{mx}#in:6"])
    S.line(f"{mx}#out:1", [f"{f1}#in:1", f"{f2}#in:1"])
    S.line(f"{p1}#out:1", [f"{s1}#in:1"]); S.line(f"{f1}#out:1", [f"{s1}#in:2"]); S.line(f"{p2}#out:1", [f"{s2}#in:1"]); S.line(f"{f2}#out:1", [f"{s2}#in:2"])
    S.line(f"{s1}#out:1", [f"{o1}#in:1"]); S.line(f"{s2}#out:1", [f"{o2}#in:1"])
    return S

def ff_block_xml(z):
    S = build_ff(); i = "      "
    head = [f'{i}<Block BlockType="SubSystem" Name="Feedforward" SID="58">', f'{i}  <P Name="Ports">[4, 2]</P>', f'{i}  <P Name="Position">[500, 77, 640, 210]</P>', f'{i}  <P Name="ZOrder">{z}</P>',
            f'{i}  <P Name="BackgroundColor">yellow</P>', f'{i}  <P Name="FontWeight">bold</P>', f'{i}  <P Name="FontSize">12</P>', f'{i}  <P Name="RequestExecContextInheritance">off</P>']
    return "\n".join(head) + "\n" + S.xml() + f"\n{i}</Block>"

def patch_top(s):
    I = "      "
    s = s.replace('<P Name="Position">[525, 77, 685, 168]</P>', '<P Name="Position">[705, 77, 865, 168]</P>', 1)       # robot, forward kinematics and XY graph move to the right
    s = s.replace('<P Name="Position">[755, 77, 885, 168]</P>', '<P Name="Position">[935, 77, 1065, 168]</P>', 1)
    s = s.replace('<P Name="Position">[960, 90, 990, 125]</P>', '<P Name="Position">[1140, 90, 1170, 125]</P>', 1)
    def line(src, old_dst_line, new):                                                                                  # replace one top-level line by new xml text
        nonlocal s
        pat = re.compile(r'      <Line>\n        <P Name="ZOrder">\d+</P>\n        <P Name="Src">%s</P>\n(?:(?!      </Line>).)*?      </Line>' % re.escape(src), re.S)
        ms = [m for m in pat.finditer(s) if old_dst_line in m.group(0)]; assert len(ms) == 1, (src, len(ms)); s = s.replace(ms[0].group(0), new)
    line("55#out:1", '<P Name="Dst">29#in:1</P>', f'''{I}<Line>
        <P Name="ZOrder">55</P>
        <P Name="Src">55#out:1</P>
        <Branch>
          <P Name="ZOrder">320</P>
          <P Name="Dst">29#in:1</P>
        </Branch>
        <Branch>
          <P Name="ZOrder">321</P>
          <P Name="Points">[20, 0; 0, 121; 140, 0; 0, -70]</P>
          <P Name="Dst">58#in:3</P>
        </Branch>
      </Line>''')
    line("55#out:2", '<P Name="Dst">53#in:1</P>', f'''{I}<Line>
        <P Name="ZOrder">56</P>
        <P Name="Src">55#out:2</P>
        <P Name="Points">[15, 0]</P>
        <Branch>
          <P Name="ZOrder">322</P>
          <P Name="Points">[0, 70]</P>
          <P Name="Dst">53#in:1</P>
        </Branch>
        <Branch>
          <P Name="ZOrder">323</P>
          <P Name="Points">[0, 104; 150, 0; 0, -56]</P>
          <P Name="Dst">58#in:4</P>
        </Branch>
      </Line>''')
    line("28#out:1", '<P Name="Dst">47#in:1</P>', f'''{I}<Line>
        <P Name="ZOrder">59</P>
        <P Name="Src">28#out:1</P>
        <P Name="Dst">58#in:1</P>
      </Line>
      <Line>
        <P Name="ZOrder">324</P>
        <P Name="Src">58#out:1</P>
        <P Name="Dst">47#in:1</P>
      </Line>''')
    line("54#out:1", '<P Name="Dst">47#in:2</P>', f'''{I}<Line>
        <P Name="ZOrder">60</P>
        <P Name="Src">54#out:1</P>
        <P Name="Dst">58#in:2</P>
      </Line>
      <Line>
        <P Name="ZOrder">325</P>
        <P Name="Src">58#out:2</P>
        <P Name="Dst">47#in:2</P>
      </Line>''')
    assert s.count('<P Name="Points">[0, 90; -344, 0]</P>') == 1; s = s.replace('<P Name="Points">[0, 90; -344, 0]</P>', '<P Name="Points">[0, 90; -524, 0]</P>')
    first_line = s.index('\n      <Line>', s.index('SID="55"')) + 1; s = s[:first_line] + ff_block_xml(319) + "\n" + s[first_line:]
    m = re.search(r'(<P Name="SIDHighWatermark">)57(</P>)', s); assert m; s = s[:m.start()] + m.group(1) + '58' + m.group(2) + s[m.end():]
    return s

if __name__ == "__main__":
    zin = zipfile.ZipFile(SRC); zout = zipfile.ZipFile(DST, 'w')
    for info in zin.infolist():
        data = zin.read(info.filename)
        if info.filename == 'simulink/stateflow.xml':
            t = data.decode('utf-8'); assert t.count(OLD) == 1; data = t.replace(OLD, NEW).encode('utf-8')
        if info.filename == 'simulink/blockdiagram.xml': data = patch_top(data.decode('utf-8')).encode('utf-8')
        zi = zipfile.ZipInfo(info.filename, date_time=info.date_time); zi.compress_type = info.compress_type; zi.external_attr = info.external_attr; zi.create_system = info.create_system
        zout.writestr(zi, data)
    zout.close()
    z = zipfile.ZipFile(DST); assert z.testzip() is None
    for part in ('simulink/stateflow.xml', 'simulink/blockdiagram.xml'): xml.dom.minidom.parseString(z.read(part))
    bd = z.read('simulink/blockdiagram.xml').decode(); sids = re.findall(r'<Block [^>]*SID="([^"]+)"', bd); assert len(sids) == len(set(sids))
    print(DST, 'ok;', len(sids), 'blocks, unique SIDs; types:', sorted(set(re.findall(r'<Block BlockType="(\w+)"', bd))))
