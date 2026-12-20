"""Generates the Simulink block 'ANFIS' (masked subsystem with the 5 layers inside, standard blocks only) as slx XML."""
import numpy as np
from xml.sax.saxutils import escape

def num(v): return f"{v:.17g}"
def vcol(a): return "[" + "; ".join(num(x) for x in a) + "]"
def vrow(a): return "[" + " ".join(num(x) for x in a) + "]"

class System:
    def __init__(self, prefix, location, depth):
        self.prefix, self.location, self.depth = prefix, location, depth
        self.blocks, self.lines, self.n, self.z = [], [], 0, 0
    def _sid(self): self.n += 1; return f"{self.prefix}::{self.n}"
    def _z(self): self.z += 1; return self.z
    def ind(self, k=0): return "  " * (self.depth + k)
    def block(self, btype, name, pos, params=(), ports=None, inner=None, mask=None, port_no=None):
        sid = self._sid(); i = self.ind(1); L = [f'{i}<Block BlockType="{btype}" Name="{escape(name)}" SID="{sid}">']
        if ports: L.append(f'{i}  <P Name="Ports">[{ports[0]}, {ports[1]}]</P>')
        L.append(f'{i}  <P Name="Position">[{pos[0]}, {pos[1]}, {pos[2]}, {pos[3]}]</P>')
        L.append(f'{i}  <P Name="ZOrder">{self._z()}</P>')
        if port_no and port_no > 1: L.append(f'{i}  <P Name="Port">{port_no}</P>')
        for k, v in params: L.append(f'{i}  <P Name="{k}">{escape(str(v))}</P>')
        if mask: L.append(f'{i}  <Mask>\n{i}    <Display>{escape(mask)}</Display>\n{i}  </Mask>')
        if inner is not None: L.append(inner.xml())
        L.append(f'{i}</Block>'); self.blocks.append("\n".join(L)); return sid
    def inport(self, name, port, pos): return self.block("Inport", name, pos, [("IconDisplay", "Port number")], port_no=port)
    def outport(self, name, port, pos): return self.block("Outport", name, pos, [("IconDisplay", "Port number")], port_no=port)
    def line(self, src, dsts, points=None, bpoints=None, name=None):
        i = self.ind(1); L = [f"{i}<Line>"]
        if name: L += [f'{i}  <P Name="Name">{name}</P>']
        L.append(f'{i}  <P Name="ZOrder">{self._z()}</P>')
        if name: L.append(f'{i}  <P Name="Labels">[0, 0]</P>')
        L.append(f'{i}  <P Name="Src">{src}</P>')
        if points: L.append(f'{i}  <P Name="Points">{points}</P>')
        if len(dsts) == 1: L.append(f'{i}  <P Name="Dst">{dsts[0]}</P>')
        else:
            for k, d in enumerate(dsts):
                L.append(f"{i}  <Branch>\n{i}    <P Name=\"ZOrder\">{self._z()}</P>")
                if bpoints and bpoints[k]: L.append(f'{i}    <P Name="Points">{bpoints[k]}</P>')
                L.append(f'{i}    <P Name="Dst">{d}</P>\n{i}  </Branch>')
        L.append(f"{i}</Line>"); self.lines.append("\n".join(L))
    def xml(self):
        i = self.ind(1)
        head = [f"{i}<System>", f'{i}  <P Name="Location">[{self.location[0]}, {self.location[1]}, {self.location[2]}, {self.location[3]}]</P>',
                f'{i}  <P Name="SetDomainSpec">off</P>', f'{i}  <P Name="DomainSpecType">Deduce</P>', f'{i}  <P Name="SIDHighWatermark">{self.n}</P>']
        return "\n".join(head + self.blocks + self.lines + [f"{i}</System>"])

GAIN_EW, GAIN_COL, GAIN_ROW = "Element-wise(K.*u)", "Matrix(K*u)", "Matrix(u*K)"
SUM_PARAMS = lambda signs: [("IconShape", "rectangular"), ("Inputs", signs), ("InputSameDT", "off"), ("OutDataTypeStr", "Inherit: Inherit via internal rule"), ("SaturateOnIntegerOverflow", "off")]
def gain(s, name, pos, K, mult=GAIN_EW): return s.block("Gain", name, pos, [("Gain", K), ("Multiplication", mult)])
def math(s, name, pos, op): return s.block("Math", name, pos, [("Operator", op)])
def const(s, name, pos, v): return s.block("Constant", name, pos, [("Value", v), ("VectorParams1D", "off")])
def summ(s, name, pos, signs): return s.block("Sum", name, pos, SUM_PARAMS(signs), ports=(len(signs.replace("|", "")), 1) if len(signs.replace("|", "")) > 1 else None)
def prod(s, name, pos, inputs, mult): return s.block("Product", name, pos, [("Inputs", inputs), ("Multiplication", mult)], ports=(len(inputs) if not inputs.isdigit() else int(inputs), 1))

def layer1(prm, box, depth):
    cx, sx, cy, sy = prm["cx"], prm["sx"], prm["cy"], prm["sy"]; xlo, xhi, ylo, yhi = box
    s = System("", (100, 100, 760, 460), depth); s.prefix = ""  # prefix set by caller
    return s

def build(prm, box, prefix="55", depth=3):
    n = len(prm["cx"]); cx, sx, cy, sy = prm["cx"], prm["sx"], prm["cy"], prm["sy"]
    xlo, xhi, ylo, yhi = box
    W = System(prefix, (60, 60, 1420, 520), depth)
    xd = W.inport("xd", 1, (30, 115, 60, 129)); yd = W.inport("yd", 2, (30, 245, 60, 259))

    # ---------------- layer 1: fuzzification ----------------
    F = System(f"{prefix}::3", (100, 100, 800, 470), depth + 2); F.n = 0
    fx = F.inport("xd", 1, (30, 55, 60, 69)); fy = F.inport("yd", 2, (30, 255, 60, 269))
    sat_x = F.block("Saturate", "limit x", (100, 48, 155, 76), [("UpperLimit", num(xhi)), ("LowerLimit", num(xlo)), ("ZeroCross", "off")])
    sub_x = summ(F, "x minus cx", (225, 45, 250, 85), "+-"); c_x = const(F, "cx", (120, 110, 190, 130), vcol(cx))
    sq_x = math(F, "square x", (305, 50, 345, 80), "square"); g_x = gain(F, "scale x", (395, 50, 465, 80), vcol(-1.0 / (2.0 * sx ** 2)))
    ex_x = math(F, "exp x", (515, 50, 555, 80), "exp"); o_x = F.outport("mx", 1, (620, 58, 650, 72))
    sat_y = F.block("Saturate", "limit y", (100, 248, 155, 276), [("UpperLimit", num(yhi)), ("LowerLimit", num(ylo)), ("ZeroCross", "off")])
    sub_y = summ(F, "y minus cy", (225, 245, 250, 285), "+-"); c_y = const(F, "cy", (120, 310, 190, 330), vrow(cy))
    sq_y = math(F, "square y", (305, 250, 345, 280), "square"); g_y = gain(F, "scale y", (395, 250, 465, 280), vrow(-1.0 / (2.0 * sy ** 2)))
    ex_y = math(F, "exp y", (515, 250, 555, 280), "exp"); o_y = F.outport("my", 2, (620, 258, 650, 272))
    for a, b in ((fx, sat_x), (sat_x, sub_x), (sub_x, sq_x), (sq_x, g_x), (g_x, ex_x), (ex_x, o_x), (fy, sat_y), (sat_y, sub_y), (sub_y, sq_y), (sq_y, g_y), (g_y, ex_y), (ex_y, o_y)):
        F.line(f"{a}#out:1", [f"{b}#in:1"])
    F.line(f"{c_x}#out:1", [f"{sub_x}#in:2"]); F.line(f"{c_y}#out:1", [f"{sub_y}#in:2"])

    # ---------------- layer 2: rules ----------------
    R = System(f"{prefix}::4", (100, 100, 560, 300), depth + 2)
    rm = R.inport("mx", 1, (30, 50, 60, 64)); ry = R.inport("my", 2, (30, 130, 60, 144))
    rp = prod(R, "rule strength mx times my", (150, 55, 195, 125), "2", "Matrix(*)")
    rr = R.block("Reshape", "all rules as a column", (265, 77, 345, 103), [("OutputDimensionality", "Column vector (2-D)")]); ro = R.outport("w", 1, (420, 83, 450, 97))
    R.line(f"{rm}#out:1", [f"{rp}#in:1"]); R.line(f"{ry}#out:1", [f"{rp}#in:2"]); R.line(f"{rp}#out:1", [f"{rr}#in:1"]); R.line(f"{rr}#out:1", [f"{ro}#in:1"])

    # ---------------- layer 3: normalisation ----------------
    N = System(f"{prefix}::5", (100, 100, 560, 320), depth + 2)
    ni = N.inport("w", 1, (30, 100, 60, 114)); ns = summ(N, "sum of the rules", (150, 175, 180, 205), "+")
    nd = prod(N, "w divided by sum", (270, 90, 315, 150), "*/", "Element-wise(.*)"); no = N.outport("wbar", 1, (395, 113, 425, 127))
    N.line(f"{ni}#out:1", [f"{nd}#in:1", f"{ns}#in:1"], bpoints=[None, "[0, 75]"]); N.line(f"{ns}#out:1", [f"{nd}#in:2"]); N.line(f"{nd}#out:1", [f"{no}#in:1"])

    # ---------------- layer 4: consequents ----------------
    C = System(f"{prefix}::6", (100, 100, 760, 560), depth + 2)
    cw = C.inport("wbar", 1, (30, 250, 60, 264)); cxi = C.inport("xd", 2, (30, 90, 60, 104)); cyi = C.inport("yd", 3, (30, 420, 60, 434))
    rows = []
    for k, yb in ((1, 40), (2, 300)):
        P, Q, Rr = prm[f"pqr{k}"][:, 0], prm[f"pqr{k}"][:, 1], prm[f"pqr{k}"][:, 2]
        gp = gain(C, f"p{k} times x", (210, yb, 280, yb + 30), vcol(P), GAIN_COL); gq = gain(C, f"q{k} times y", (210, yb + 55, 280, yb + 85), vcol(Q), GAIN_COL)
        cr = const(C, f"r{k}", (210, yb + 115, 280, yb + 135), vcol(Rr)); sf = summ(C, f"f{k} = p x + q y + r", (350, yb + 25, 375, yb + 125), "+++")
        pw = prod(C, f"w times f{k}", (450, yb + 45, 495, yb + 105), "**", "Element-wise(.*)"); ow = C.outport(f"wf{k}", k, (570, yb + 68, 600, yb + 82))
        C.line(f"{gp}#out:1", [f"{sf}#in:1"]); C.line(f"{gq}#out:1", [f"{sf}#in:2"]); C.line(f"{cr}#out:1", [f"{sf}#in:3"])
        C.line(f"{sf}#out:1", [f"{pw}#in:2"]); C.line(f"{pw}#out:1", [f"{ow}#in:1"]); rows.append((gp, gq, pw))
    C.line(f"{cxi}#out:1", [f"{rows[0][0]}#in:1", f"{rows[1][0]}#in:1"]); C.line(f"{cyi}#out:1", [f"{rows[0][1]}#in:1", f"{rows[1][1]}#in:1"])
    C.line(f"{cw}#out:1", [f"{rows[0][2]}#in:1", f"{rows[1][2]}#in:1"])

    # ---------------- wrapper: layers as coloured subsystems ----------------
    def layer(name, pos, ports, color, inner): return W.block("SubSystem", name, pos, [("BackgroundColor", color), ("FontWeight", "bold"), ("FontSize", "11")], ports=ports, inner=inner)
    # note: the wrapper SIDs of the layers are 55::3..6, created in this order after the two inports (55::1, 55::2)
    l1 = layer("Fuzzification Layer", (140, 80, 320, 300), (2, 2), "lightBlue", F)
    l2 = layer("Rule Layer", (400, 130, 560, 250), (2, 1), "cyan", R)
    l3 = layer("Normalization Layer", (640, 150, 800, 230), (1, 1), "yellow", N)
    l4 = layer("Consequent Layer", (900, 80, 1100, 300), (3, 2), "orange", C)
    assert (l1, l2, l3, l4) == (f"{prefix}::3", f"{prefix}::4", f"{prefix}::5", f"{prefix}::6"), (l1, l2, l3, l4)
    s1 = summ(W, "Sum 1", (1170, 120, 1200, 150), "+"); s2 = summ(W, "Sum 2", (1170, 230, 1200, 260), "+")
    o1 = W.outport("theta1d", 1, (1260, 128, 1290, 142)); o2 = W.outport("theta2d", 2, (1260, 238, 1290, 252))
    W.line(f"{xd}#out:1", [f"{l1}#in:1", f"{l4}#in:2"], points="[20, 0]", bpoints=[None, "[0, -82; 790, 0; 0, 150]"])
    W.line(f"{yd}#out:1", [f"{l1}#in:2", f"{l4}#in:3"], points="[20, 0]", bpoints=[None, "[0, 88; 790, 0; 0, -77]"])
    W.line(f"{l1}#out:1", [f"{l2}#in:1"], name="mx"); W.line(f"{l1}#out:2", [f"{l2}#in:2"], name="my")
    W.line(f"{l2}#out:1", [f"{l3}#in:1"], name="w"); W.line(f"{l3}#out:1", [f"{l4}#in:1"], name="wbar")
    W.line(f"{l4}#out:1", [f"{s1}#in:1"]); W.line(f"{l4}#out:2", [f"{s2}#in:1"])
    W.line(f"{s1}#out:1", [f"{o1}#in:1"]); W.line(f"{s2}#out:1", [f"{o2}#in:1"])
    return W

ICON = ("color('blue'); plot(0:0.02:1, 0.20+0.50*exp(-((0:0.02:1)-0.26).^2/0.012));\n"
        "color('green'); plot(0:0.02:1, 0.20+0.50*exp(-((0:0.02:1)-0.50).^2/0.012));\n"
        "color('red'); plot(0:0.02:1, 0.20+0.50*exp(-((0:0.02:1)-0.74).^2/0.012));\n"
        "color('black'); text(0.5, 0.92, 'ANFIS', 'horizontalAlignment', 'center');\n"
        "text(0.5, 0.04, '2 in - 2 out', 'horizontalAlignment', 'center');\n"
        "port_label('input', 1, 'xd'); port_label('input', 2, 'yd'); port_label('output', 1, 'th1'); port_label('output', 2, 'th2');")

def anfis_block_xml(prm, box, sid="55", position=(165, 91, 320, 164), name="ANFIS", depth=3):
    W = build(prm, box, prefix=sid, depth=depth + 1)
    i = "  " * depth
    head = [f'{i}<Block BlockType="SubSystem" Name="{name}" SID="{sid}">', f'{i}  <P Name="Ports">[2, 2]</P>',
            f'{i}  <P Name="Position">[{position[0]}, {position[1]}, {position[2]}, {position[3]}]</P>', f'{i}  <P Name="ZOrder">317</P>',
            f'{i}  <P Name="BackgroundColor">lightBlue</P>', f'{i}  <P Name="FontWeight">bold</P>', f'{i}  <P Name="FontSize">12</P>',
            f'{i}  <P Name="RequestExecContextInheritance">off</P>', f'{i}  <Mask>', f'{i}    <Display>{escape(ICON)}</Display>', f'{i}  </Mask>']
    return "\n".join(head) + "\n" + W.xml() + f"\n{i}</Block>"

if __name__ == "__main__":
    d = np.load("anfis_shared_params.npz"); prm = {k: d[k] for k in ("cx", "sx", "cy", "sy", "pqr1", "pqr2")}; box = tuple(d["box"])
    xml = anfis_block_xml(prm, box); open("anfis_block.xml", "w").write(xml); print(len(xml), "characters of XML")
    import xml.dom.minidom as md; md.parseString(xml.encode()); print("well-formed")
