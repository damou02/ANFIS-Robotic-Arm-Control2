"""Builds Case5_ANFIS_HighAccuracy_v3.slx (ANFIS block diagram) from the Case 4 model: new block, new gains/N, new model name."""
import re, sys, zipfile, xml.dom.minidom
SRC = sys.argv[1]; DST = sys.argv[2]; BLOCK = sys.argv[3]
OLD, NEW = 'Case4_PID_Gripper_ANFIS', 'Case5_ANFIS_HighAccuracy_v3'
GAINS = {'PID Controller': (19.2, 64, 0.842, 1000), 'PID Controller1': (4.62, 15.4, 0.201, 1000)}      # P, I, D, N
block_xml = open(BLOCK).read()
zin = zipfile.ZipFile(SRC); zout = zipfile.ZipFile(DST, 'w')
for info in zin.infolist():
    data = zin.read(info.filename)
    if info.filename == 'simulink/stateflow.xml':
        s = data.decode('utf-8'); assert s.count(OLD) == 1; s = s.replace(OLD, NEW)
        s, n1 = re.subn(r'[ \t]*<chart id="26">.*?</chart>\n?', '', s, flags=re.S); s, n2 = re.subn(r'[ \t]*<instance id="34">.*?</instance>\n?', '', s, flags=re.S); assert (n1, n2) == (1, 1)
        data = s.encode('utf-8')
    if info.filename == 'simulink/blockdiagram.xml':
        s = data.decode('utf-8')
        pat = re.compile(r'      <Block BlockType="SubSystem" Name="inverse_kinematics" SID="55">.*?\n      </Block>', re.S); assert len(pat.findall(s)) == 1
        s = pat.sub(lambda m: block_xml, s)
        for name, vals in GAINS.items():
            blk = re.search(r'<Block BlockType="Reference" Name="%s"[^>]*>.*?</Block>' % re.escape(name), s, re.S).group(0); new = blk
            for key, val in zip('PIDN', vals):
                p = r'(<P Name="%s">)[^<]*(</P>)' % key; assert len(re.findall(p, new)) == 1
                new = re.sub(p, lambda mm: mm.group(1) + f'{val:g}' + mm.group(2), new)
            s = s.replace(blk, new)
        data = s.encode('utf-8')
    zi = zipfile.ZipInfo(info.filename, date_time=info.date_time); zi.compress_type = info.compress_type; zi.external_attr = info.external_attr; zi.create_system = info.create_system
    zout.writestr(zi, data)
zout.close()
z = zipfile.ZipFile(DST); assert z.testzip() is None
for part in ('simulink/stateflow.xml', 'simulink/blockdiagram.xml'): xml.dom.minidom.parseString(z.read(part))
bd = z.read('simulink/blockdiagram.xml').decode()
sids = re.findall(r'<Block [^>]*SID="([^"]+)"', bd); assert len(sids) == len(set(sids)), 'duplicate SIDs'
types = sorted(set(re.findall(r'<Block BlockType="(\w+)"', bd))); print(DST, 'ok;', len(sids), 'blocks with unique SIDs; block types:', types)
