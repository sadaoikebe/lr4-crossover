"""Builds, places and routes the whole board from the schematic netlist (see doc/layout.md).

usage (KiCad 10 bundled python):
    kicad-cli sch export netlist --format kicadsexpr -o lr4.net lr4-crossover.kicad_sch
    python tools/route_board.py lr4.net lr4-crossover.kicad_pcb [--nozone]
"""
import pcbnew, sys, math, os, re

NETLIST, OUT = sys.argv[1], sys.argv[2]
PRJ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
KIFP = os.environ.get('KICAD10_FOOTPRINT_DIR') or os.path.join(os.path.dirname(os.path.dirname(sys.executable)), 'share', 'kicad', 'footprints')
MM = pcbnew.FromMM; mm = pcbnew.ToMM
F, Bk = pcbnew.F_Cu, pcbnew.B_Cu
def V(p): return pcbnew.VECTOR2I(MM(p[0]), MM(p[1]))

# ---------------------------------------------------------------- netlist -> footprints
def sx_parse(t):
    tok = re.findall(r'"(?:\\.|[^"\\])*"|[()]|[^\s()"]+', t)
    def rd(i):
        out = []
        while i < len(tok):
            k = tok[i]
            if k == '(':
                sub, i = rd(i + 1); out.append(sub)
            elif k == ')':
                return out, i + 1
            else:
                out.append(k[1:-1] if k.startswith('"') else k); i += 1
        return out, i
    return rd(0)[0][0]
def find(n, key): return [c for c in n if isinstance(c, list) and c and c[0] == key]
def one(n, key):
    r = find(n, key); return r[0][1] if r and len(r[0]) > 1 else ''

root = sx_parse(open(NETLIST, encoding='utf-8').read())
COMP = {}
for c in find(find(root, 'components')[0], 'comp'):
    props = {p[1][1]: (p[2][1] if len(p[2]) > 1 else '') for p in find(c, 'property') if len(p) > 2}
    COMP[one(c, 'ref')] = dict(value=one(c, 'value'), fp=one(c, 'footprint'), props=props,
                               path=one(find(c, 'sheetpath')[0], 'tstamps') + one(c, 'tstamps'))
NETS = {one(n, 'name'): [(one(x, 'ref'), one(x, 'pin')) for x in find(n, 'node')] for n in find(find(root, 'nets')[0], 'net')}
PADNET = {(r, p): name for name, nodes in NETS.items() for r, p in nodes}

B = pcbnew.BOARD()
NI = {}
for name in sorted(NETS):
    n = pcbnew.NETINFO_ITEM(B, name); B.Add(n); NI[name] = n
FP = {}
def load(lib, name):
    f = pcbnew.FootprintLoad(os.path.join(PRJ if lib == 'lr4' else KIFP, lib + '.pretty'), name)
    assert f, (lib, name)
    f.SetFPID(pcbnew.LIB_ID(lib, name)); return f
for ref in sorted(COMP):
    c = COMP[ref]
    f = load(*c['fp'].split(':'))
    f.SetReference(ref); f.SetValue(c['value']); f.SetPath(pcbnew.KIID_PATH(c['path']))
    if c['props'].get('LCSC'):
        f.SetField('LCSC', c['props']['LCSC'])
        fld = f.GetField('LCSC'); fld.SetVisible(False); fld.SetLayer(pcbnew.F_Fab)
    for p in f.Pads():
        n = PADNET.get((ref, p.GetNumber()))
        if n: p.SetNet(NI[n])
    B.Add(f); FP[ref] = f

# ---------------------------------------------------------------- helpers
ROT = {'L': 0, 'R': 180, 'D': 90, 'U': 270}
OPP = {'L': 'R', 'R': 'L', 'U': 'D', 'D': 'U'}
PLACED = set()
def place(ref, x, y, rot):
    f = FP[ref]; f.SetPosition(V((x, y))); f.SetOrientationDegrees(rot); PLACED.add(ref)
def padnet(ref, net):
    ps = [p for p in FP[ref].Pads() if p.GetNetname() == net]
    assert ps, (ref, net, [p.GetNetname() for p in FP[ref].Pads()])
    return ps
def put(ref, x, y, d, net):
    """2-pin part: the pad on `net` faces direction d"""
    p = padnet(ref, net)[0]
    place(ref, x, y, ROT[d if p.GetNumber() == '1' else OPP[d]])
def pp(ref, key):
    """pad position by number ('1') or by net name"""
    for p in FP[ref].Pads():
        if p.GetNumber() == key or p.GetNetname() == key:
            q = p.GetPosition(); return (mm(q.x), mm(q.y))
    raise KeyError((ref, key))
def other(ref, net):
    n = [p.GetNetname() for p in FP[ref].Pads() if p.GetNetname() != net]
    assert len(n) == 1, (ref, net, n); return n[0]
def net_of(ref, pin): return PADNET[(ref, pin)]
def part(a, b, prefix=None):
    """the 2-pin part that joins nets a and b"""
    r = [x for x, f in FP.items() if f.GetPadCount() == 2 and {p.GetNetname() for p in f.Pads()} == {a, b}
         and (prefix is None or x.startswith(prefix))]
    assert len(r) == 1, (a, b, r); return r[0]
def parts(a, b, value):
    r = [x for x, f in FP.items() if f.GetPadCount() == 2 and {p.GetNetname() for p in f.Pads()} == {a, b}
         and COMP[x]['value'] == value]
    return sorted(r, key=lambda s: int(re.sub(r'\D', '', s)))
TR = []
def tr(net, pts, w=0.25, layer=F):
    ni = NI[net]
    for a, b in zip(pts[:-1], pts[1:]):
        if abs(a[0] - b[0]) < 1e-6 and abs(a[1] - b[1]) < 1e-6: continue
        t = pcbnew.PCB_TRACK(B); t.SetStart(V(a)); t.SetEnd(V(b)); t.SetWidth(MM(w)); t.SetLayer(layer); t.SetNet(ni); B.Add(t)
        TR.append((net, layer, a, b, w))
VIAS = []
def via(net, p, d=0.6, drill=0.3):
    v = pcbnew.PCB_VIA(B); v.SetPosition(V(p)); v.SetDrill(MM(drill))
    v.SetWidth(F, MM(d))
    v.SetLayerPair(F, Bk); v.SetNet(NI[net]); B.Add(v); VIAS.append((net, p, d))
def gv(p, frm=None, w=0.3):
    via('GND', p)
    if frm is not None: tr('GND', [frm, p], w)
def pv(p, frm=None, w=0.8):
    """ground via for power parts"""
    via('GND', p, 0.8, 0.4)
    if frm is not None: tr('GND', [frm, p], w)
def hop(net, a, b):
    """cross under top copper: via, back-side track, via"""
    via(net, a); via(net, b); tr(net, [a, b], 0.25, Bk)
def neck(net, x, y0, y1, yn, w):
    """vertical run x from y0 to y1 with 0.25 necks around each y in yn"""
    y = y0; s = 1 if y1 > y0 else -1
    for q in sorted(yn, reverse=s < 0):
        tr(net, [(x, y), (x, q - s * 0.9)], w); tr(net, [(x, q - s * 0.9), (x, q + s * 0.9)], 0.25); y = q + s * 0.9
    tr(net, [(x, y), (x, y1)], w)

P24, VREF, GND, PVCC = '+24V', 'VREF', 'GND', 'PVCC'
X0, X1, Y0, Y1 = 100.0, 227.0, 65.0, 155.0        # board outline
X = 142.0                                          # op-amp column of the filter rows
Y_WL, Y_TL, Y_TR, Y_WR = 89.0, 103.0, 117.0, 131.0
XT = X + 10.4                                      # +24V trunk (passes under the 100R output resistors)

# ---------------------------------------------------------------- filter rows
def common(U, Y, cdec):
    c = lambda x, y: (X + x, Y + y)
    place(U, X, Y, 0)
    OA, PA, PB, OB = [f"Net-({U}{s})" for s in ('A--', 'A-+', 'B-+', 'B--')]
    tr(OA, [c(-1.9, -1.905), c(-1.9, -0.635)], 0.3)
    tr(OB, [c(1.9, -0.635), c(1.9, 0.635)], 0.3)
    tr(GND, [pp(U, '4'), c(-2.9, 1.905), c(-2.9, 3.4)], 0.4); via(GND, c(-2.9, 3.4))
    put(cdec, X + 1.7, Y - 3.55, 'R', P24)
    tr(P24, [pp(U, '8'), pp(cdec, P24)], 0.4)
    gv(c(-0.4, -3.55), pp(cdec, GND), 0.4)
    return c, OA, PA, PB, OB

def lp_row(U, Y, IN, A, Bs, cdec, rout):
    c, OA, PA, PB, OB = common(U, Y, cdec)
    Ra, Rb, C1, C2, Cg = A
    MA = other(Ra, IN)
    put(Rb, X - 5.3, Y + 0.635, 'R', PA); put(Ra, X - 8.4, Y + 0.635, 'L', IN)
    put(C1, X - 6.125, Y - 1.7, 'U', OA); put(C2, X - 7.725, Y - 1.7, 'U', OA)
    put(Cg, X - 4.55, Y + 2.95, 'U', PA)
    tr(PA, [pp(U, '3'), pp(Rb, PA), pp(Cg, PA)])
    tr(MA, [pp(Ra, MA), pp(Rb, MA), pp(C1, MA), pp(C2, MA)])
    tr(OA, [pp(U, '1'), c(-4.6, -1.905), c(-5.17, -2.475), pp(C1, OA), pp(C2, OA)])
    tr(GND, [pp(Cg, GND), c(-3.225, 3.725), c(-2.9, 3.4)], 0.3)
    Ra2, Rb2, C3, C4, Cg2 = Bs
    MB = other(Ra2, OA)
    put(Rb2, X + 5.3, Y + 1.905, 'L', PB)
    put(C3, X + 6.125, Y - 0.43, 'U', OB); put(C4, X + 7.725, Y - 0.43, 'U', OB)
    put(Cg2, X + 4.55, Y + 4.22, 'U', PB); put(Ra2, X + 6.15, Y + 4.22, 'D', OA)
    tr(PB, [pp(U, '5'), pp(Rb2, PB), pp(Cg2, PB)])
    tr(MB, [pp(Ra2, MB), pp(Rb2, MB), pp(C3, MB), pp(C4, MB)])
    put(rout, XT, Y - 1.205, 'L', OB)
    tr(OB, [pp(U, '7'), c(4.2, -0.635), c(4.77, -1.205), pp(C3, OB), pp(C4, OB), pp(rout, OB)])
    tr(OA, [pp(U, '2'), c(-1.3, -0.635), c(-0.7, -0.035), c(-0.7, 5.5), c(-0.1, 6.1), c(5.55, 6.1), c(6.15, 5.5), pp(Ra2, OA)])
    gv(c(3.3, 4.995), pp(Cg2, GND))

def hp_row(U, Y, IN, A, Bs, cdec):
    c, OA, PA, PB, OB = common(U, Y, cdec)
    Ca, Cb, Rf, Rg1, Rg2 = A
    MA = other(Ca, IN); mid = other(Rg2, VREF)
    put(Cb, X - 5.3, Y + 0.635, 'R', PA); put(Ca, X - 8.4, Y + 0.635, 'L', IN)
    put(Rf, X - 6.1, Y - 1.7, 'U', OA)
    put(Rg1, X - 4.55, Y + 2.95, 'U', PA); put(Rg2, X - 6.9, Y + 3.775, 'L', VREF)
    tr(PA, [pp(U, '3'), pp(Cb, PA), pp(Rg1, PA)])
    tr(MA, [pp(Ca, MA), pp(Cb, MA), pp(Rf, MA)])
    tr(OA, [pp(U, '1'), c(-4.6, -1.905), c(-5.2, -2.525), pp(Rf, OA)])
    tr(mid, [pp(Rg1, mid), pp(Rg2, mid)])
    Ca2, Cb2, Rf2, Rg3, Rg4 = Bs
    MB = other(Ca2, OA); mid2 = other(Rg4, VREF)
    put(Cb2, X + 5.3, Y + 1.905, 'L', PB); put(Rf2, X + 6.1, Y - 0.43, 'U', OB)
    put(Rg3, X + 4.55, Y + 4.22, 'U', PB); put(Ca2, X + 6.15, Y + 4.22, 'D', OA)
    put(Rg4, X + 2.2, Y + 5.3, 'L', VREF)
    tr(PB, [pp(U, '5'), pp(Cb2, PB), pp(Rg3, PB)])
    tr(MB, [pp(Rf2, MB), pp(Cb2, MB), pp(Ca2, MB)])
    tr(OB, [pp(U, '7'), c(4.2, -0.635), c(4.82, -1.255), pp(Rf2, OB)])
    tr(mid2, [pp(Rg3, mid2), c(4.3, 5.3), pp(Rg4, mid2)])
    tr(OA, [pp(U, '2'), c(-1.3, -0.635), c(-0.7, -0.035), c(-0.7, 3.6), c(-0.08, 4.22), c(5.2, 4.22), c(5.75, 4.77), pp(Ca2, OA)])
    return pp(Rg2, VREF), pp(Rg4, VREF), pp(Rf2, OB)

BL, BR = 'Net-(U1A--)', 'Net-(U1B--)'
lp_row('U2', Y_WL, BL, ('R3', 'R4', 'C2', 'C3', 'C4'), ('R5', 'R6', 'C5', 'C6', 'C7'), 'C30', 'R7')
v3a, v3b, o3 = hp_row('U3', Y_TL, BL, ('C9', 'C10', 'R9', 'R10', 'R11'), ('C11', 'C12', 'R12', 'R13', 'R14'), 'C31')
v5a, v5b, o5 = hp_row('U5', Y_TR, BR, ('C22', 'C23', 'R26', 'R27', 'R28'), ('C24', 'C25', 'R29', 'R30', 'R31'), 'C33')
lp_row('U4', Y_WR, BR, ('R20', 'R21', 'C15', 'C16', 'C17'), ('R22', 'R23', 'C18', 'C19', 'C20'), 'C32', 'R24')
T_WL, T_TL, T_TR, T_WR = pp('R3', BL), pp('C9', BL), pp('C22', BR), pp('R20', BR)
YG24, YGV = 111.9, 111.0          # +24V and VREF lines in the gap between the two tweeter rows
YV2 = 124.6                       # VREF line under the tweeter R row

# ---------------------------------------------------------------- input jack, attenuator, buffer U1
CX, CY = 123.5, 110.0
place('J1', X0, CY, -90)
place('U1', CX, CY, -90)
PA1, PB1 = 'Net-(U1A-+)', 'Net-(U1B-+)'
AL, AR, INL, INR = '/ATT_L', '/ATT_R', '/IN_L', '/IN_R'
put('C1', CX - 1.585, CY - 7.1, 'R', PA1); put('R2', CX - 1.46, CY - 5.0, 'R', PA1)
put('R1', CX - 4.3, CY - 7.9, 'D', AL)
put('C14', CX - 2.855, CY + 5.0, 'R', PB1); put('R19', CX - 2.73, CY + 7.1, 'R', PB1)
put('R18', CX - 5.4, CY + 5.8, 'D', AR)
put('C29', CX + 1.905, CY + 5.3, 'U', P24)
tr(PA1, [pp('U1', '3'), pp('R2', PA1), pp('C1', PA1)])
tr(PB1, [pp('U1', '5'), pp('C14', PB1), pp('R19', PB1)])
gv((CX - 4.3, CY - 9.8), pp('R1', GND)); gv((CX - 5.4, CY + 3.6), pp('R18', GND))
tr(GND, [pp('U1', '4'), (CX - 1.905, CY - 1.4), (CX - 1.9, CY - 0.7)], 0.4); via(GND, (CX - 1.9, CY - 0.7))
tr(P24, [pp('U1', '8'), pp('C29', P24)], 0.4)
gv((CX + 1.905, CY + 7.2), pp('C29', GND), 0.4)
p1, p2, p6, p7 = (pp('U1', k) for k in '1267')
tr(BL, [(p2[0], CY - 3.25), (p1[0], CY - 3.25)], 0.3)
tr(BL, [p1, (p1[0], CY - 3.8), (p1[0] + 2.565, T_TL[1]), T_TL], 0.3)
tr(BL, [(129.0, T_TL[1]), (129.0, T_WL[1] + 1.8), (130.8, T_WL[1]), T_WL], 0.3)
tr(BR, [(p6[0], CY + 3.25), (p7[0], CY + 3.25)], 0.3)
tr(BR, [p7, (p7[0], CY + 3.3), (CX, CY + 3.935), (CX, CY + 6.8), (CX + 1.6, CY + 8.4), (128.0, CY + 8.4), (128.765, T_TR[1]), T_TR], 0.3)
tr(BR, [(128.4, CY + 8.4), (129.4, CY + 9.4), (129.4, T_WR[1] - 1.4), (130.8, T_WR[1]), T_WR], 0.3)

# slide switch at the left edge, lever sticking out; pole A (pads 1-4) = R channel on the front side,
# pole B (pads 5-8) = L channel, escaping on the back side through the gap between pads 1 and 2
SX, SY = 104.2, 127.5
place('SW1', SX, SY, -90)
A2, A3, B2, B3 = 'Net-(SW1-A2)', 'Net-(SW1-A3)', 'Net-(SW1-B2)', 'Net-(SW1-B3)'
put('R47', 109.2, 127.5, 'U', INR)              # 15k, straddles the ATT_R track
put('R46', 109.1, 130.6, 'U', A2)               # 4.7k
put('R45', 111.7, 131.425, 'L', A3)             # 2.2k to GND
tr(INR, [pp('SW1', '1'), (107.2, 123.5), (109.2, 125.5), pp('R47', INR)], 0.3)
tr(INR, [pp('J1', '3'), (110.9, 115.5), (110.9, 119.5), (106.9, 123.5), pp('SW1', '1')], 0.3)
tr(A2, [pp('SW1', '3'), (108.3, 129.5), pp('R46', A2), pp('R47', A2)], 0.3)
tr(A3, [pp('SW1', '4'), pp('R46', A3), pp('R45', A3)], 0.3)
gv((113.8, 131.425), pp('R45', GND))
put('R50', 113.6, 121.3, 'U', INL)              # 15k
put('R49', 113.6, 124.4, 'U', B2)               # 4.7k
put('R48', 113.6, 127.5, 'U', B3)               # 2.2k to GND, straddles the ATT_R track
gv((113.6, 129.6), pp('R48', GND))
tr(B2, [pp('R50', B2), pp('R49', B2)], 0.3); tr(B3, [pp('R49', B3), pp('R48', B3)], 0.3)
tr(AR, [pp('SW1', '2'), (118.2, 127.5), (118.2, 118.2), pp('R18', AR)], 0.25)
a = pp('C14', AR); tr(AR, [pp('R18', AR), (a[0] - 0.6, pp('R18', AR)[1]), (a[0], a[1] + 0.9), a], 0.25)
s5, s6, s7, s8 = (pp('SW1', k) for k in '5678')
YB = {INL: 125.0, B3: 125.5, B2: 125.95, AL: 126.4}
tr(INL, [s8, (s8[0], YB[INL]), (109.6, YB[INL]), (110.3, 124.3)], 0.2, Bk); via(INL, (110.3, 124.3))
tr(INL, [pp('J1', '1'), (112.2, 107.0), (112.2, 122.4), (110.3, 124.3)], 0.3)
tr(INL, [(112.2, pp('R50', INL)[1]), pp('R50', INL)], 0.3)
tr(B3, [s5, (SX - 3.0, s5[1]), (SX - 3.0, YB[B3]), (111.1, YB[B3]), (111.6, 125.0)], 0.2, Bk); via(B3, (111.6, 125.0))
tr(B3, [(111.6, 125.0), (112.6, 125.0), pp('R49', B3)], 0.3)
tr(B2, [s6, (SX - 2.5, s6[1]), (SX - 2.5, YB[B2]), (115.0, YB[B2]), (115.0, 122.85)], 0.2, Bk); via(B2, (115.0, 122.85))
tr(B2, [(115.0, 122.85), (113.6, 122.85)], 0.3)
tr(AL, [s7, (s7[0], YB[AL]), (116.3, YB[AL])], 0.2, Bk); via(AL, (116.3, YB[AL]))
a = pp('R1', AL)
tr(AL, [(116.3, YB[AL]), (116.3, a[1] + 2.6), (118.3, a[1] + 0.6), (a[0] - 0.3, a[1] + 0.6), a], 0.25)
tr(AL, [a, pp('C1', AL)], 0.25)
gv((SX + 2.6, SY - 6.15), pp('SW1', '9'));

# ---------------------------------------------------------------- tweeter level + buffer U6
C6X, C6Y = 157.0, 110.0
place('U6', C6X, C6Y, -90)
WA, WB, OA6, OB6 = 'Net-(U6A-+)', 'Net-(U6B-+)', 'Net-(U6A--)', 'Net-(U6B--)'
place('RV1', C6X - 0.635, C6Y - 6.3, -90); place('RV2', C6X - 1.905, C6Y + 6.3, 90)
put('R15', C6X - 4.1, C6Y - 4.85, 'R', WA)
put('R32', C6X - 4.7, C6Y + 6.225, 'U', WB)
OB3, OB5 = 'Net-(U3B--)', 'Net-(U5B--)'
r1 = pp('RV1', '1'); tr(OB3, [o3, (o3[0], C6Y - 9.1), (o3[0] + 0.5, C6Y - 9.6), (r1[0], C6Y - 9.6), r1])
tr(WA, [pp('RV1', '2'), pp('U6', '3')], 0.3); tr(WA, [pp('RV1', '2'), pp('R15', WA)])
r1 = pp('RV2', '1'); tr(OB5, [o5, (o5[0] + 0.48, C6Y + 6.225), (153.2, C6Y + 6.225), (r1[0], r1[1] - 0.98), r1])
tr(WB, [pp('RV2', '2'), pp('U6', '5')], 0.3)
a = pp('R32', WB); tr(WB, [pp('RV2', '2'), (a[0] + 0.55, C6Y + 4.85), a])
u = lambda n: pp('U6', n)
tr(OA6, [(u('1')[0], C6Y - 1.8), (u('2')[0], C6Y - 1.8)], 0.3)
tr(OB6, [(u('6')[0], C6Y + 1.8), (u('7')[0], C6Y + 1.8)], 0.3)
put('R16', 161.6, C6Y - 4.7, 'L', OA6); put('R33', 161.6, C6Y + 4.5, 'L', OB6)
tr(OA6, [u('1'), (u('1')[0], C6Y - 4.4), (u('1')[0] + 0.3, C6Y - 4.7), pp('R16', OA6)])
tr(OB6, [u('7'), (u('7')[0], C6Y + 3.9), (u('7')[0] + 0.6, C6Y + 4.5), pp('R33', OB6)])
put('C34', 161.25, C6Y + 2.475, 'L', P24)
tr(P24, [u('8'), pp('C34', P24)], 0.4)
gv((162.025, C6Y + 1.4), pp('C34', GND))
tr(GND, [u('4'), (C6X - 2.75, C6Y - 2.475)], 0.4); via(GND, (C6X - 2.75, C6Y - 2.475))

# ---------------------------------------------------------------- +24V for the op-amps
XS = 180.0                         # PVCC spine (see the amplifier section)
XSD = 177.2                        # SDZ line, left of the spine
YF = Y_TL - 3.55                   # feeder of the tweeter L row
put('R36', 164.0, C6Y - 1.5, 'U', P24); put('R37', 164.0, C6Y + 1.6, 'U', VREF)
place('C27', 169.6, 101.5, 0)      # + (pad 1) left
place('C28', 169.6, 109.6, 0)
put('R44', XSD, 96.0, 'R', PVCC)   # 10R from the spine, straddles the SDZ line
tr(PVCC, [pp('R44', PVCC), (XS - 1.0, 96.0)], 0.6)
c27 = pp('C27', '1')
tr(P24, [pp('R44', P24), (c27[0], 96.0), c27], 0.5)
tr(P24, [c27, (165.3, 103.1), (165.3, 106.6), (164.4, 107.5), pp('R36', P24)], 0.5)
for q in ((174.8, 101.0), (174.8, 102.0)): via(GND, q)
tr(GND, [pp('C27', '2'), (174.8, 101.5)], 1.0); tr(GND, [(174.8, 101.0), (174.8, 102.0)], 0.6)
tr(P24, [pp('R36', P24), (162.9, C6Y - 1.7), (161.6, C6Y - 1.7)], 0.4)
tr(P24, [(161.6, YF), (161.6, C6Y - 5.6)], 0.4)                          # under R16 and R52 into the U6 pocket
tr(P24, [(161.6, C6Y - 5.6), (161.6, C6Y - 2.1)], 0.25); tr(P24, [(161.6, C6Y - 2.1), (161.6, C6Y - 0.5)], 0.4)
tr(P24, [(161.6, YF), pp('C31', P24)], 0.4)
neck(P24, XT, YF, Y_WL - 3.55, [Y_WL - 1.205], 0.5)                     # under R7 to the woofer L row
tr(P24, [(XT, Y_WL - 3.55), pp('C30', P24)], 0.4)
a = pp('C33', P24)
tr(P24, [(161.6, C6Y - 0.5), (160.5, C6Y + 0.6), (154.3, C6Y + 0.6), (153.7, C6Y + 1.2), (153.7, C6Y + 2.6), (152.85, a[1]), a], 0.4)
tr(P24, [(160.5, C6Y + 0.6), (160.5, C6Y + 1.6), pp('C34', P24)], 0.4)
tr(P24, [a, (a[0], YG24), (127.6, YG24), (127.6, CY + 3.6), (126.675, CY + 4.525), pp('C29', P24)], 0.5)
# under C22 (first capacitor of the tweeter R row) down to the woofer R row
xn = pp('C22', BR)[0] + 0.775
tr(P24, [(xn, YG24), (xn, Y_TR - 0.3)], 0.4); tr(P24, [(xn, Y_TR - 0.3), (xn, Y_TR + 1.6)], 0.25)
a = pp('C32', P24)
tr(P24, [(xn, Y_TR + 1.6), (xn - 0.6, Y_TR + 2.2), (xn - 0.6, Y_WR - 5.45), (xn, Y_WR - 4.85), (a[0], Y_WR - 4.85), a], 0.4)
# power LED
put('R35', 159.0, 96.4, 'R', P24); put('D2', 155.9, 96.4, 'R', 'Net-(D2-A)')
tr('Net-(D2-A)', [pp('R35', 'Net-(D2-A)'), pp('D2', 'Net-(D2-A)')])
tr(P24, [pp('R35', P24), (pp('R35', P24)[0], YF)], 0.3)
gv((153.9, 96.4), pp('D2', GND))

# ---------------------------------------------------------------- VREF
vj = (164.0, C6Y + 0.05)
tr(VREF, [pp('R36', VREF), pp('R37', VREF)], 0.4); tr(VREF, [vj, (165.6, vj[1]), pp('C28', '1')], 0.5)
tr(GND, [pp('R37', GND), pp('C34', GND)], 0.3)
for q in ((174.45, 109.1), (174.45, 110.1)): via(GND, q)
tr(GND, [pp('C28', '2'), (174.45, 109.6)], 1.0)
# branch 1: hop under the +24V drop, through the U6 channel into the gap between the tweeter rows, on to U1
V1, V2 = (160.55, C6Y - 1.0), (162.55, C6Y - 0.8)
via(VREF, V1); via(VREF, V2)
tr(VREF, [pp('R36', VREF), V2], 0.3); tr(VREF, [V2, V1], 0.3, Bk)
xv = pp('R15', VREF)[0]
tr(VREF, [V1, (160.15, C6Y - 0.6), (xv, C6Y - 0.6)], 0.3)
r3 = pp('RV1', '3')
tr(VREF, [(xv, YGV), (xv, r3[1] + 0.7), (xv + 0.7, r3[1]), r3], 0.3)
xc = (pp('C14', '1')[0] + pp('C14', '2')[0]) / 2
tr(VREF, [(xv, YGV), (127.6, YGV), (127.1, CY + 0.5), (xc, CY + 0.5)], 0.3)
tr(VREF, [v3a, (v3a[0], YGV)], 0.3); tr(VREF, [v3b, (v3b[0], YGV)], 0.3)
a = pp('R19', VREF); b = pp('R2', VREF)
tr(VREF, [a, (xc, a[1] - 0.7), (xc, b[1] + 0.57), b])
# branch 2: under R33 to the tweeter R row
tr(VREF, [(165.1, vj[1]), (165.1, C6Y + 3.0), (164.6, C6Y + 3.5), (161.6, C6Y + 3.5), (161.6, C6Y + 9.7), (pp('R32', VREF)[0], C6Y + 9.7), pp('R32', VREF)], 0.3)
r3 = pp('RV2', '3'); tr(VREF, [r3, (r3[0], C6Y + 9.7)], 0.3)
xr = pp('R32', VREF)[0]
tr(VREF, [(xr, C6Y + 9.7), (xr, YV2 - 0.6), (xr - 0.6, YV2), (v5a[0], YV2), v5a], 0.3)
tr(VREF, [v5b, (v5b[0], YV2)], 0.3)

# ---------------------------------------------------------------- amplifier enable delay (SDZ)
SDZ, NSD = '/SDZ', 'Net-(D3-A)'
place('C73', 170.0, 119.9, 270)    # + (pad 1) up
put('D3', 176.8, 108.0, 'R', PVCC)
put('R41', XSD, 110.6, 'R', PVCC)
put('R43', 176.375, 112.95, 'U', NSD)
put('R42', 176.375, 116.6, 'U', NSD)
tr(PVCC, [pp('D3', PVCC), (XS - 1.0, 108.0)], 0.6); tr(PVCC, [pp('R41', PVCC), (XS - 1.0, 110.6)], 0.6)
c73 = pp('C73', '1')
tr(NSD, [c73, (175.4, c73[1]), pp('R42', NSD)], 0.3)
tr(NSD, [(175.4, c73[1]), (175.4, 108.0), pp('D3', NSD)], 0.3)
tr(NSD, [(175.4, 110.6), pp('R41', NSD)], 0.3); tr(NSD, [(175.4, 112.125), pp('R43', NSD)], 0.3)
gv((176.375, 118.6), pp('R42', GND))
for q in ((167.2, 123.9), (172.8, 123.9)): pv(q, pp('C73', '2'), 1.0)
a = pp('R43', SDZ)
tr(SDZ, [a, (XSD, a[1])], 0.25)

# ---------------------------------------------------------------- power amplifiers
XI = 195.5                         # IC column
YA = -0.325                        # the L channel pins mirror the R channel pins about this local y
XL = 15.2                          # inductor column (local)
XC = 20.9                          # output filter capacitors (local)
XJ = 222.1                         # speaker terminal pins (absolute)
XHL, XHR = 176.2, 184.0            # signal hops under the spine: via columns
XSY = 182.8                        # SYNC line, right of the spine

def amp(U, yc, far_top, in_r, ref_r, in_l, ref_l):
    L = lambda x, y: (XI + x, yc + y)
    n = lambda pin: net_of(U, str(pin))
    place(U, XI, yc, 0)
    py = lambda k: (-4.875 + 0.65 * (k - 1)) if k <= 16 else (4.875 - 0.65 * (k - 17))
    # ----- left side: inputs, gain, GVDD
    for k in (1, 9, 12, 13, 14, 15): tr(GND, [L(-3.65, py(k)), L(-2.2, py(k))], 0.3)
    for k in (22, 25, 28): tr(GND, [L(3.65, py(k)), L(2.2, py(k))], 0.3)
    tr(SDZ, [L(-3.65, py(2)), L(-4.9, py(2)), L(-4.9, -6.2), L(-5.3, -6.6), L(-11.5, -6.6)])
    hop(SDZ, (XSD, yc - 6.6), L(-11.5, -6.6))
    # R input (pin 4) and its return (pin 5)
    cin = part(in_r, n(4)); put(cin, XI - 9.0, yc - 5.3, 'R', n(4))
    tr(n(4), [L(-3.65, py(4)), L(-5.4, py(4)), L(-5.4, -4.9), L(-5.8, -5.3), pp(cin, n(4))])
    tr(in_r, [pp(cin, in_r), L(-11.5, -5.3)]); hop(in_r, (XHL, yc - 5.3), L(-11.5, -5.3))
    cg = part(ref_r, n(5)); put(cg, XI - 9.0, yc - 3.2, 'R', n(5))
    tr(n(5), [L(-3.65, py(5)), L(-5.9, py(5)), L(-5.9, -2.8), L(-6.3, -3.2), pp(cg, n(5))])
    tr(ref_r, [pp(cg, ref_r), L(-11.5, -3.2)]); hop(ref_r, (XHL, yc - 3.2), L(-11.5, -3.2))
    # GVDD (pins 6 + 7)
    cv = part(GND, n(7), 'C'); put(cv, XI - 9.0, yc - 1.1, 'R', n(7))
    tr(n(7), [L(-3.65, py(6)), L(-3.65, py(7))], 0.4)
    gain = n(8)
    r2 = [x for x in FP if x.startswith('R') and {p.GetNetname() for p in FP[x].Pads()} == {gain, n(7)}]
    if r2:
        put(r2[0], XI - 6.4, yc - 0.35, 'U', n(7))
        tr(n(7), [L(-3.65, py(7)), L(-5.9, py(7)), pp(r2[0], n(7)), pp(cv, n(7))])
    else:
        tr(n(7), [L(-3.65, py(7)), L(-6.4, py(7)), L(-6.6, -1.1), pp(cv, n(7))])
    gv(L(-11.3, -1.1), pp(cv, GND))
    rg = part(GND, gain, 'R'); put(rg, XI - 9.0, yc + 0.75, 'R', gain)
    if r2:
        tr(gain, [L(-3.65, py(8)), L(-5.3, py(8)), L(-5.3, 0.2), L(-5.575, 0.475), pp(r2[0], gain), L(-7.4, 0.475), L(-7.675, 0.75), pp(rg, gain)])
    else:
        tr(gain, [L(-3.65, py(8)), L(-5.9, py(8)), L(-5.9, 0.35), L(-6.3, 0.75), pp(rg, gain)])
    gv(L(-11.2, 0.75), pp(rg, GND))
    # L input (pin 10) and its return (pin 11)
    cin = part(in_l, n(10)); put(cin, XI - 9.0, yc + 2.6, 'R', n(10))
    tr(n(10), [L(-3.65, py(10)), L(-5.4, py(10)), L(-5.4, 2.2), L(-5.8, 2.6), pp(cin, n(10))])
    tr(in_l, [pp(cin, in_l), L(-11.5, 2.6)]); hop(in_l, (XHL, yc + 2.6), L(-11.5, 2.6))
    cg = part(ref_l, n(11)); put(cg, XI - 9.0, yc + 4.7, 'R', n(11))
    tr(n(11), [L(-3.65, py(11)), L(-4.9, py(11)), L(-4.9, 4.3), L(-5.3, 4.7), pp(cg, n(11))])
    tr(ref_l, [pp(cg, ref_l), L(-11.5, 4.7)]); hop(ref_l, (XHL, yc + 4.7), L(-11.5, 4.7))
    # SYNC (pin 16) leaves under the end of the package
    tr('/SYNC', [L(-3.65, py(16)), L(-3.65, 5.9), L(-4.25, 6.5), (XSY, yc + 6.5)])

    # ----- right side: two bridge outputs, mirrored about YA
    m = lambda y, s: y if s < 0 else 2 * YA - y
    outs = []
    for s, po, bo, pi, bi in ((-1, 29, 30, 27, 26), (1, 21, 20, 23, 24)):
        M = lambda x, y: L(x, m(y, s))
        yLo, yLi = YA + s * 11.4, YA + s * 3.8
        # outer output
        no, nbo = n(po), n(bo)
        tr(no, [L(3.65, py(po)), M(4.75, -2.925), M(6.9, -2.925), M(6.9, -3.525)], 0.4)
        tr(no, [M(4.75, -2.85), M(6.9, -2.85)], 0.7)
        tr(no, [M(6.9, -3.525), L(6.9, yLo)], 1.2)
        tr(no, [L(6.9, yLo), L(XL - 3.025, yLo)], 1.5)
        cb = part(no, nbo); put(cb, XI + 6.1, yc + m(-3.9, s), 'L', nbo)
        tr(nbo, [L(3.65, py(bo)), M(4.9, -3.575), pp(cb, nbo)])
        # inner output
        ni_, nbi = n(pi), n(bi)
        tr(ni_, [L(3.65, py(pi)), M(4.9, -1.625)], 0.4)
        tr(ni_, [M(4.9, -1.825), M(8.4, -1.825), L(10.7, yLi)], 0.8)
        tr(ni_, [L(10.7, yLi), L(XL - 3.025, yLi)], 1.2)
        tr(ni_, [M(4.9, -1.625), M(4.9, -1.825)], 0.4)
        cb = part(ni_, nbi)
        if s < 0:
            put(cb, XI + 6.1, yc - 0.5, 'L', nbi)
            tr(nbi, [L(3.65, py(bi)), L(4.6, py(bi)), L(5.0, -0.6), pp(cb, nbi)])
            tr(ni_, [pp(cb, ni_), L(6.875, -1.6)], 0.4)
        else:
            put(cb, XI + 9.15, yc - 0.2, 'L', nbi)
            tr(nbi, [L(3.65, py(bi)), L(7.5, py(bi)), L(7.9, -0.075), pp(cb, nbi)])
            q = pp(cb, ni_); tr(ni_, [q, (q[0], yc + 1.175 + (q[0] - XI - 8.4))], 0.4)
        # inductors, filter capacitors, terminal
        ycen = YA + s * 7.6
        pair = {}
        for nn, yL in ((no, yLo), (ni_, yLi)):
            ind = [x for x in FP if x.startswith('L') and nn in {p.GetNetname() for p in FP[x].Pads()}][0]
            put(ind, XI + XL, yc + yL, 'L', nn)
            spk = other(ind, nn)
            d = 1 if ycen > yL else -1
            cf = part(spk, GND)
            put(cf, XI + XC, yc + yL + d * 0.95, 'U' if d > 0 else 'D', spk)
            pv(L(XC, yL + d * 3.05), pp(cf, GND), 0.8)
            pair[yL] = spk
        yu, yl = sorted(pair)
        tr(GND, [L(XC, yu + 3.05), L(XC, yl - 3.05)], 0.8)
        J = [x for x in FP if x.startswith('J') and net_of(x, '2') == pair[yu]][0]
        assert net_of(J, '1') == pair[yl]
        place(J, XJ, yc + ycen + 2.5, 90)
        for yL, k in ((yu, '2'), (yl, '1')):
            q = pp(J, k)
            tr(pair[yL], [L(XL + 3.025, yL), L(XC + 1.2, yL), (XI + XC + 1.2 + abs(q[1] - yc - yL), q[1]), q], 1.5)
        outs.append(J)

    # ----- supply ends: ceramics from the PVCC pins straight to a ground tongue of the thermal pad
    for s, pins, caps in ((-1, (31, 32), ('1n', '100n')), (1, (19, 18, 17), ('1n', '100n', '1u'))):
        own = [x for x in ('C40', 'C41', 'C42', 'C43', 'C44', 'C45') if U == 'U7'] or ['C59', 'C60', 'C61', 'C62', 'C63', 'C64']
        tr(PVCC, [L(3.65, py(pins[0])), L(3.65, py(pins[-1]))], 0.4)
        tr(PVCC, [L(3.75, s * 4.65 if s < 0 else 4.0), L(3.75, s * 5.6)], 1.3)
        rows = [6.65, 8.25, 10.1][:len(caps)]
        tr(GND, [L(1.0, s * 4.6), L(1.0, s * (rows[-1] + 0.1))], 2.4)
        for val, r in zip(caps, rows):
            c = [x for x in own if COMP[x]['value'] == val and x not in PLACED][0]
            put(c, XI + (2.6 if val == '1u' else 2.575), yc + s * r, 'R', PVCC)
        for q in ((0.5, s * 6.9), (0.5, s * 8.2)): via(GND, L(*q))
        ybr = s * (11.2 if len(caps) == 2 else 13.1)
        if (s < 0) == far_top:           # far end: branch to the spine and its own bulk capacitor
            tr(PVCC, [L(4.25, s * 5.9), L(4.25, ybr)], 2.6)
            tr(PVCC, [L(4.25, ybr), (XS, yc + ybr)], 2.5)
            cb = [x for x in own if COMP[x]['value'] == '470u'][0]
            place(cb, XS, yc + ybr + s * 4.0, 90 if s < 0 else 270)
            g = pp(cb, '2')
            for dy in (-1.2, 1.2):
                pv((g[0] - 2.3, g[1] + dy)); pv((g[0] + 2.3, g[1] + dy))
                tr(GND, [(g[0] - 2.3, g[1] + dy), (g[0] + 2.3, g[1] + dy)], 1.0)
            far = yc + ybr
        else:
            mid = yc + s * 5.9
    return far, mid

YC7, YC8 = 89.0, 131.0
far7, mid7 = amp('U7', YC7, True, '/OUT_WL', '/REF_WL', '/OUT_TL', '/REF_TL')
far8, mid8 = amp('U8', YC8, False, '/OUT_TR', '/REF_TR', '/OUT_WR', '/REF_WR')

# supply: jack -> D1 -> C74 -> strip between the two ICs -> branch -> spine -> far ends
YJ = 110.1
XM = XI + 4.25                     # PVCC strip joining the facing ends of the two ICs
YMB = 102.3                        # branch from the strip to the spine
VIN = '/VIN'                       # jack side of the reverse-polarity diode
place('J4', 213.25, YJ, 180)
place('D1', 208.0, YJ, 0)          # K (pad 1) left
place('C74', XI + 0.25, YJ, 180)   # + (pad 1) right, on the strip
tr(VIN, [pp('J4', '1'), pp('D1', '2')], 1.8)
tr(PVCC, [pp('D1', '1'), (XM, YJ)], 3.0)
tr(PVCC, [(XM, mid7), (XM, mid8)], 2.6)
tr(PVCC, [(XM, YMB), (XS, YMB)], 3.0)
tr(PVCC, [(XS, far7), (XS, far8)], 4.0)
g = pp('C74', '2')
for q in ((g[0] - 2.9, g[1] - 0.9), (g[0] - 2.9, g[1] + 0.9), (g[0], g[1] - 2.2), (g[0], g[1] + 2.2)): pv(q, g, 1.0)
for q in ((219.5, YJ + 3.5), (221.8, YJ), (219.4, YJ - 4.8)): pv(q)
tr(GND, [(219.5, YJ), (219.5, YJ + 3.5)], 1.2); tr(GND, [(219.5, YJ), (221.8, YJ)], 1.2); tr(GND, [(216.2, YJ - 4.8), (219.4, YJ - 4.8)], 1.2)

# supply-loss shutdown: Q1 is on while the jack voltage is above the zener threshold; when it is not, Q2 pulls SDZ low.
# The sense line leaves the jack side of D1, crosses under the strip on the back and ends at the zener.
NZ, NB, NX = 'Net-(D4-A)', 'Net-(Q1-B)', 'Net-(Q1-C)'
YV = 114.6
a = pp('D1', '2')
put(part(VIN, GND), 203.6, YV + 0.825, 'U', VIN)                       # bleeder, on the sense line
rb = part(VIN, GND)
tr(VIN, [a, (a[0], YV), (202.3, YV)], 0.3)
gv((204.9, YV + 1.65), pp(rb, GND))
via(VIN, (202.3, YV)); via(VIN, (197.5, 116.5))
tr(VIN, [(202.3, YV), (200.4, 116.5), (197.5, 116.5)], 0.25, Bk)
YR = 117.3
put('D4', 195.2, YR, 'R', VIN)
tr(VIN, [(197.5, 116.5), (197.0, YR), pp('D4', VIN)], 0.3)
rz, rg, rp = part(NZ, NB), part(NB, GND), part(PVCC, NX)
put(rz, 192.0, YR, 'R', NZ); put(rg, 188.9, YR, 'R', NB)
tr(NZ, [pp('D4', NZ), pp(rz, NZ)], 0.3)
tr(NB, [pp(rz, NB), pp(rg, NB)], 0.3)
place('Q1', 192.4, 119.9, 0); place('Q2', 188.6, 122.0, 270)
b = pp('Q1', '1'); tr(NB, [(b[0], YR), b], 0.3)
put(rp, 198.0, 119.6, 'R', PVCC)
c = pp('Q1', '3'); tr(NX, [pp(rp, NX), (c[0] + 0.3, 119.6), c], 0.25)
b = pp('Q2', '1'); tr(NX, [c, (c[0], 122.6), (b[0], 122.6), b], 0.25)
e = pp('Q1', '2'); gv((e[0], e[1] + 0.9), e)
e = pp('Q2', '2'); g = pp(rg, GND); gv((e[0], 119.2), e); tr(GND, [g, (e[0], 119.2)], 0.3)
c = pp('Q2', '3'); tr(SDZ, [c, (c[0], YC8 - 6.6)], 0.25)

# control lines
tr(SDZ, [(XSD, YC7 - 6.6), (XSD, YC8 - 6.6)], 0.25)
tr('/SYNC', [(XSY, YC7 + 6.5), (XSY, YMB - 2.2)]); hop('/SYNC', (XSY, YMB - 2.2), (XSY, YMB + 2.2))
tr('/SYNC', [(XSY, YMB + 2.2), (XSY, YC8 + 6.5)])

# crossover outputs to the amplifier inputs. Each output travels as a pair with its return, which is tied to
# ground through 100R next to the source, so the amplifier's differential input sees the crossover's ground.
RWL, RTL, RTR, RWR = '/REF_WL', '/REF_TL', '/REF_TR', '/REF_WR'
put('R51', 155.6, Y_WL + 0.4, 'R', RWL); gv((153.6, Y_WL + 0.9), pp('R51', GND))
put('R54', 155.6, Y_WR + 0.4, 'R', RWR); gv((153.6, Y_WR + 0.9), pp('R54', GND))
put('R52', 161.6, C6Y - 3.0, 'R', RTL); gv((159.95, C6Y - 1.8), pp('R52', GND))
put('R53', 161.6, C6Y + 6.1, 'R', RTR); gv((159.8, C6Y + 6.1), pp('R53', GND))
a = pp('R7', '/OUT_WL');  y = YC7 - 5.3; tr('/OUT_WL', [a, (XHL - abs(a[1] - y), a[1]), (XHL, y)], 0.3)
a = pp('R51', RWL);       y = YC7 - 3.2; tr(RWL, [a, (a[0] + 0.8, a[1] - 0.8), (XHL - abs(a[1] - 0.8 - y), a[1] - 0.8), (XHL, y)], 0.3)
a = pp('R24', '/OUT_WR'); y = YC8 + 2.6; tr('/OUT_WR', [a, (XHL - abs(a[1] - y), a[1]), (XHL, y)], 0.3)
a = pp('R54', RWR);       y = YC8 + 4.7; tr(RWR, [a, (a[0] + 0.8, a[1] - 0.8), (XHL - abs(a[1] - 0.8 - y), a[1] - 0.8), (XHL, y)], 0.3)
a = pp('R16', '/OUT_TL'); y = YC7 + 2.6; tr('/OUT_TL', [a, (164.0, a[1]), (164.0, y + 1.6), (165.6, y), (XHL, y)], 0.3)
a = pp('R52', RTL);       y = YC7 + 4.7; tr(RTL, [a, (163.0, a[1] - 0.4), (164.0, a[1] - 0.4), (164.6, a[1] - 1.0), (164.6, y + 1.6), (166.2, y), (XHL, y)], 0.3)
a = pp('R33', '/OUT_TR'); y = YC8 - 5.3; tr('/OUT_TR', [a, (164.0, a[1]), (164.0, y - 0.1), (165.4, y + 1.3), (XHL - 1.3, y + 1.3), (XHL, y)], 0.3)
a = pp('R53', RTR);       y = YC8 - 3.2; tr(RTR, [a, (163.4, a[1]), (163.4, y), (163.8, y + 0.4), (XHL - 0.4, y + 0.4), (XHL, y)], 0.3)
for q in ((170.5, 94.85), (173.0, 94.85), (168.0, 94.85), (158.6, 122.3)): via(GND, q)   # keeps enclosed pockets of the front pour connected

# ---------------------------------------------------------------- outline, mounting holes
EDGE = pcbnew.Edge_Cuts
CH = 3.0
pts = [(X0 + CH, Y0), (X1 - CH, Y0), (X1, Y0 + CH), (X1, Y1 - CH), (X1 - CH, Y1), (X0 + CH, Y1), (X0, Y1 - CH), (X0, Y0 + CH)]
for a, b in zip(pts, pts[1:] + pts[:1]):
    s = pcbnew.PCB_SHAPE(B); s.SetShape(pcbnew.SHAPE_T_SEGMENT); s.SetStart(V(a)); s.SetEnd(V(b)); s.SetLayer(EDGE); s.SetWidth(MM(0.1)); B.Add(s)
HOLES = [(X0 + 4, Y0 + 4.5), (X1 - 4, Y0 + 4.5), (X0 + 4, Y1 - 4.5), (X1 - 4, Y1 - 4.5)]
for i, q in enumerate(HOLES):
    f = load('MountingHole', 'MountingHole_3.2mm_M3'); f.SetReference('H%d' % (i + 1)); f.SetPosition(V(q))
    f.SetAttributes(pcbnew.FP_BOARD_ONLY | pcbnew.FP_EXCLUDE_FROM_BOM | pcbnew.FP_EXCLUDE_FROM_POS_FILES)
    f.Reference().SetVisible(False); B.Add(f)
missing = sorted(set(FP) - PLACED)
assert not missing, missing

# ---------------------------------------------------------------- ground stitching
def seg_d(p, a, b):
    ax, ay = a; bx, by = b; px, py_ = p; dx, dy = bx - ax, by - ay; L2 = dx * dx + dy * dy
    t = 0 if L2 == 0 else max(0, min(1, ((px - ax) * dx + (py_ - ay) * dy) / L2))
    return math.hypot(px - ax - t * dx, py_ - ay - t * dy)
CRT = []
for f in B.GetFootprints():
    bb = f.GetCourtyard(pcbnew.F_CrtYd).BBox()
    CRT.append((mm(bb.GetLeft()) - 0.5, mm(bb.GetTop()) - 0.5, mm(bb.GetRight()) + 0.5, mm(bb.GetBottom()) + 0.5))
PADS = [(mm(p.GetPosition().x), mm(p.GetPosition().y), max(mm(p.GetSize(F).x), mm(p.GetSize(F).y)) / 2) for f in B.GetFootprints() for p in f.Pads()]
nst = 0
if '--nostitch' not in sys.argv:
    for i in range(int((X1 - X0) / 4)):
        for j in range(int((Y1 - Y0) / 4)):
            p = (X0 + 2.0 + i * 4.0, Y0 + 3.0 + j * 4.0)
            if not (X0 + 1.5 < p[0] < X1 - 1.5 and Y0 + 1.5 < p[1] < Y1 - 1.5): continue
            if any(l < p[0] < r and t < p[1] < b for l, t, r, b in CRT): continue
            if any(seg_d(p, a, b_) < w / 2 + 0.75 for n, ly, a, b_, w in TR): continue
            if any(math.hypot(p[0] - q[0], p[1] - q[1]) < 1.3 for n, q, d in VIAS): continue
            if any(math.hypot(p[0] - x, p[1] - y) < r + 0.8 for x, y, r in PADS): continue
            via(GND, p); nst += 1
print('stitch', nst)

# ---------------------------------------------------------------- silkscreen
SILK = pcbnew.F_SilkS
def ref(r, x, y, h=0.8, ang=0):
    t = FP[r].Reference(); t.SetVisible(True); t.SetPosition(V((x, y))); t.SetTextAngleDegrees(ang)
    t.SetTextSize(pcbnew.VECTOR2I(MM(h), MM(h))); t.SetTextThickness(MM(0.13))
    t.SetHorizJustify(pcbnew.GR_TEXT_H_ALIGN_CENTER); t.SetVertJustify(pcbnew.GR_TEXT_V_ALIGN_CENTER)
def text(s, x, y, h=1.0, th=0.15, ang=0):
    t = pcbnew.PCB_TEXT(B); t.SetText(s); t.SetLayer(SILK); t.SetPosition(V((x, y))); t.SetTextAngleDegrees(ang)
    t.SetTextSize(pcbnew.VECTOR2I(MM(h), MM(h))); t.SetTextThickness(MM(th)); B.Add(t)
for r, f in FP.items():
    f.Reference().SetVisible(False)
    f.Value().SetVisible(False)
for r in ('U1', 'U2', 'U3', 'U4', 'U5', 'U6'):
    q = FP[r].GetPosition(); ref(r, mm(q.x) - (4.7 if r in ('U1', 'U6') else 2.5), mm(q.y) - (0 if r in ('U1', 'U6') else 3.5))
ref('U6', 152.6, C6Y - 2.6)
ref('U7', XI - 2.0, YC7 - 6.6, 1.0); ref('U8', XI - 2.0, YC8 - 6.6, 1.0)
ref('RV1', 156.4, C6Y - 11.0); ref('RV2', 158.6, C6Y + 8.2)
for s_, Y in (('WOOFER L', Y_WL), ('TWEETER L', Y_TL), ('TWEETER R', Y_TR), ('WOOFER R', Y_WR)): text(s_, X - 8.2, Y - 5.9)
text('IN', 104.5, CY - 11.0, 1.2, 0.18); text('L', 114.4, CY - 4.6); text('R', 113.5, CY + 4.0)
text('ATT', 110.0, SY + 9.3, 1.2, 0.18)
text('0 / -10 / -20 dB', 110.0, SY + 11.2, 0.9, 0.13); text('(lever up = 0 dB)', 110.0, SY + 12.8, 0.8, 0.12)
for J, s_ in (('WOOFER_L', 'WOOFER L'), ('TWEETER_L', 'TWEETER L'), ('TWEETER_R', 'TWEETER R'), ('WOOFER_R', 'WOOFER R')):
    j_ = [x for x in FP if COMP[x]['value'] == 'SPK_' + J][0]
    q = pp(j_, '2'); text(s_, 220.6, q[1] - 4.2, 0.9, 0.14)
text('DC 24V', 207.6, YJ + 3.5, 1.0); text('SPK + = UPPER PIN', 207.3, YJ - 5.9, 0.8, 0.12)
text('PWR', 157.4, 94.6, 0.8, 0.12)
text('LR4 CROSSOVER 2.89 kHz + 4CH AMP   rev 2', 139.0, Y0 + 3.6, 1.2, 0.18)

# ---------------------------------------------------------------- zones
def zone(layer):
    z = pcbnew.ZONE(B); z.SetLayer(layer); z.SetNet(NI[GND]); z.SetZoneName('GND')
    o = z.Outline(); o.NewOutline()
    for p in ((X0, Y0), (X1, Y0), (X1, Y1), (X0, Y1)): o.Append(MM(p[0]), MM(p[1]))
    z.SetLocalClearance(MM(0.3)); z.SetMinThickness(MM(0.25))
    z.SetThermalReliefGap(MM(0.3)); z.SetThermalReliefSpokeWidth(MM(0.5))
    z.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL)
    z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
    B.Add(z); return z
for r in ('U7', 'U8', 'C27', 'C28', 'C40', 'C59', 'C73', 'C74'):      # no thermal reliefs on the heat and supply paths
    for p in FP[r].Pads(): p.SetLocalZoneConnection(pcbnew.ZONE_CONNECTION_FULL)
if '--nozone' not in sys.argv:
    zs = [zone(F), zone(Bk)]
    pcbnew.ZONE_FILLER(B).Fill(B.Zones())
pro = OUT[:-len('kicad_pcb')] + 'kicad_pro'
keep = open(pro, 'rb').read() if os.path.exists(pro) else None
pcbnew.SaveBoard(OUT, B)
if keep is not None: open(pro, 'wb').write(keep)   # SaveBoard rewrites the project file; put it back
print('tracks', len(TR), 'vias', len(VIAS))
