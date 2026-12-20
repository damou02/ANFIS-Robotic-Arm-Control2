"""v5 = v4 with the torque filter 0.00005 s and PID bandwidth 300 rad/s (maximum accuracy)."""
import re, sys, zipfile, xml.dom.minidom
SRC, DST = sys.argv[1], sys.argv[2]
OLD, NEW = 'Case5_ANFIS_Perfect_v4', 'Case5_ANFIS_MaxAccuracy_v5'
GAINS = {'PID Controller': (1080, 27000, 6.46, 10000), 'PID Controller1': (260, 6500, 1.55, 10000)}        # P, I, D, N
TAU_SID = ('30', '33'); TAU = '0.00005'
zin = zipfile.ZipFile(SRC); zout = zipfile.ZipFile(DST, 'w')
for info in zin.infolist():
    data = zin.read(info.filename)
    if info.filename == 'simulink/stateflow.xml':
        s = data.decode('utf-8'); assert s.count(OLD) == 1; data = s.replace(OLD, NEW).encode('utf-8')
    if info.filename == 'simulink/blockdiagram.xml':
        s = data.decode('utf-8')
        for name, vals in GAINS.items():
            blk = re.search(r'<Block BlockType="Reference" Name="%s"[^>]*>.*?</Block>' % re.escape(name), s, re.S).group(0); new = blk
            for key, val in zip('PIDN', vals):
                p = r'(<P Name="%s">)[^<]*(</P>)' % key; assert len(re.findall(p, new)) == 1
                new = re.sub(p, lambda mm: mm.group(1) + f'{val:g}' + mm.group(2), new)
            s = s.replace(blk, new)
        for sid in TAU_SID:
            blk = re.search(r'<Block BlockType="Reference" Name="[^"]*" SID="%s">.*?</Block>' % sid, s, re.S).group(0)
            p = r'(<P Name="InputFilterTimeConstant">)[^<]*(</P>)'; assert len(re.findall(p, blk)) == 1 and 'Simulink-PS' in blk
            s = s.replace(blk, re.sub(p, lambda mm: mm.group(1) + TAU + mm.group(2), blk))
        data = s.encode('utf-8')
    zi = zipfile.ZipInfo(info.filename, date_time=info.date_time); zi.compress_type = info.compress_type; zi.external_attr = info.external_attr; zi.create_system = info.create_system
    zout.writestr(zi, data)
zout.close()
z = zipfile.ZipFile(DST); assert z.testzip() is None
for part in ('simulink/stateflow.xml', 'simulink/blockdiagram.xml'): xml.dom.minidom.parseString(z.read(part))
bd = z.read('simulink/blockdiagram.xml').decode(); sf = z.read('simulink/stateflow.xml').decode()
sids = re.findall(r'<Block [^>]*SID="([^"]+)"', bd); assert len(sids) == len(set(sids))
for n in ('PID Controller', 'PID Controller1'):
    x = re.search(r'<Block BlockType="Reference" Name="%s"[^>]*>.*?</Block>' % n, bd, re.S).group(0); print(n, {k: re.findall(r'<P Name="%s">([^<]*)</P>' % k, x)[0] for k in 'PIDN'})
for sid in TAU_SID:
    x = re.search(r'<Block BlockType="Reference" Name="[^"]*" SID="%s">.*?</Block>' % sid, bd, re.S).group(0); print('converter', sid, re.findall(r'<P Name="(?:FilteringAndDerivatives|SimscapeFilterOrder|InputFilterTimeConstant)">([^<]*)', x))
print('animation call:', re.findall(r"robot_animation\('([^']*)'", sf), '| ANFIS block present:', 'Name="ANFIS"' in bd, '| unique SIDs:', len(sids))
