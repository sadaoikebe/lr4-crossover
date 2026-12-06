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
    COMP[one(c, 'ref')] = dict(value=one(c, 'value'), fp=one(c, 'footprint'), props=props, flags={p[1][1] for p in find(c, 'property')},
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
    if 'dnp' in c['flags']:                      # pads only
        f.SetDNP(True)
    if 'exclude_from_bom' in c['flags']:         # test points
        f.SetAttributes(f.GetAttributes() | pcbnew.FP_EXCLUDE_FROM_BOM | pcbnew.FP_EXCLUDE_FROM_POS_FILES)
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

P24, P24B, VREF, GND, PVCC = '+24V', '+24VB', 'VREF', 'GND', 'PVCC'
X0, X1, Y0, Y1 = 100.0, 238.0, 63.0, 197.0        # board outline
X = 142.0                                          # op-amp column of the filter rows
# rows, top to bottom: woofer L equaliser and low-pass (-> U7), tweeter L and R (-> U6 -> U8), woofer R equaliser and low-pass (-> U12)
Y_LL, Y_WL, Y_TL, Y_TR, Y_LR, Y_WR = 75.0, 89.0, 117.0, 131.0, 150.0, 164.0
XT = X + 10.4                                      # +24V trunk (passes under the output resistors of the woofer rows)
def nets_of(ref): return {p.GetNetname() for p in FP[ref].Pads()}
def fp_is(ref, name): return COMP[ref]['fp'].endswith(name)

# ---------------------------------------------------------------- filter rows
def common(U, Y, cdec, sup=P24, follower_b=True):
    c = lambda x, y: (X + x, Y + y)
    place(U, X, Y, 0)
    OA, PA, PB, OB = [net_of(U, k) for k in '1357']
    assert net_of(U, '2') == OA and (net_of(U, '6') == OB) == follower_b
    tr(OA, [c(-1.9, -1.905), c(-1.9, -0.635)], 0.3)
    if follower_b: tr(OB, [c(1.9, -0.635), c(1.9, 0.635)], 0.3)
    tr(GND, [pp(U, '4'), c(-2.9, 1.905), c(-2.9, 3.4)], 0.4); via(GND, c(-2.9, 3.4))
    put(cdec, X + 1.7, Y - 3.55, 'R', sup)
    tr(sup, [pp(U, '8'), pp(cdec, sup)], 0.4)
    gv(c(-0.4, -3.55), pp(cdec, GND), 0.4)
    return c, OA, PA, PB, OB

def rpart(net, value):
    r = [x for x, f in FP.items() if x.startswith('R') and f.GetPadCount() == 2 and net in nets_of(x) and COMP[x]['value'] == value and x not in PLACED]
    assert len(r) == 1, (net, value, r); return r[0]

def lt_row(U, Y, IN, cdec, cref, sup):
    """Woofer equaliser: half A = subsonic high-pass (Sallen-Key follower), half B = Linkwitz transform (inverting).
    Left of the IC: the high-pass parts. Right, above the S (summing node) bus: the feedback networks, joined by the
    output bus at the top. Right, below the S bus: the input networks, fed by the high-pass output that crosses under the IC."""
    c, OA, PA, VR, OUT = common(U, Y, cdec, sup, False)
    S = net_of(U, '6'); assert VR == VREF
    # ----- high-pass: IN - Ca - M - Cb - (+), Rf from M to the output, Rg1 + Rg2 from (+) to VREF
    Cb = [x for x in FP if x.startswith('C') and PA in nets_of(x)][0]; M = other(Cb, PA)
    Ca = part(IN, M, 'C'); Rf = part(M, OA, 'R')
    Rg1 = [x for x in FP if x.startswith('R') and PA in nets_of(x)][0]; mid = other(Rg1, PA); Rg2 = part(mid, VREF)
    put(Cb, X - 6.2, Y + 0.635, 'R', PA); put(Ca, X - 10.95, Y + 0.635, 'L', IN)
    put(Rf, X - 8.575, Y - 2.1, 'U', OA)
    put(Rg1, X - 4.55, Y + 3.4, 'U', PA); put(Rg2, X - 6.9, Y + 4.225, 'L', VREF)
    tr(PA, [pp(U, '3'), pp(Cb, PA), pp(Rg1, PA)])
    tr(M, [pp(Ca, M), pp(Cb, M)]); tr(M, [pp(Rf, M), c(-8.575, 0.635)])
    tr(OA, [pp(U, '1'), c(-4.6, -1.905), c(-5.62, -2.925), pp(Rf, OA)])
    tr(mid, [pp(Rg1, mid), pp(Rg2, mid)])
    va = c(-7.725, 5.8)                                   # VREF arrives here
    tr(VREF, [pp(Rg2, VREF), va], 0.3)
    # ----- (+) input of the transform: VREF through a hop under the IC, 100n at the pin
    vb = c(3.3, 3.3)
    hop(VREF, va, vb)
    put(cref, X + 4.9, Y + 3.2, 'U', VREF)
    tr(VREF, [pp(U, '5'), c(4.3, 1.905), pp(cref, VREF)]); tr(VREF, [vb, c(3.3, 1.905)])
    gv(c(4.9, 5.4), pp(cref, GND))
    # ----- feedback networks (above): Cf, R2 + C2 || C2, R3 - R3 with C3 to ground
    Cf = parts(S, OUT, '22p')[0]
    R2f = rpart(S, '120k'); N2 = other(R2f, S); C2c, C2d = parts(N2, OUT, '10n')
    R3a = rpart(S, '91k'); T3 = other(R3a, S); R3b = part(T3, OUT, 'R')
    C3a = parts(T3, GND, '100n')[0]; C3b = parts(T3, GND, '10n')[0]
    put(Cf, X + 5.6, Y - 2.9, 'D', S)
    put(R2f, X + 7.2, Y - 1.0, 'D', S); put(C2c, X + 7.2, Y - 4.3, 'D', N2); put(C2d, X + 8.8, Y - 4.3, 'D', N2)
    put(R3a, X + 10.4, Y - 1.0, 'D', S); put(R3b, X + 10.4, Y - 4.3, 'D', T3)
    put(C3a, X + 13.6, Y - 3.2, 'L', T3); put(C3b, X + 12.9, Y - 1.0, 'L', T3)
    YS, YO = 0.635, -6.5
    tr(S, [pp(U, '6'), c(10.4, YS)], 0.25)
    for r in (Cf, R2f, R3a): q = pp(r, S); tr(S, [q, (q[0], Y + YS)])
    tr(OUT, [pp(U, '7'), c(4.0, -0.635), c(4.0, YO), c(18.0, YO)], 0.25)
    for r in (Cf, C2c, C2d, R3b): q = pp(r, OUT); tr(OUT, [q, (q[0], Y + YO)])
    tr(N2, [pp(R2f, N2), pp(C2c, N2), pp(C2d, N2)])
    tr(T3, [pp(R3a, T3), pp(R3b, T3)]); tr(T3, [c(10.4, -2.65), c(12.125, -2.65)]); tr(T3, [pp(C3a, T3), pp(C3b, T3)])
    # ----- input networks (below): R2 + C2 || C2, R1 - R1 with C1 to ground
    R2i = rpart(OA, '120k'); N1 = other(R2i, OA); C2a, C2b = parts(N1, S, '10n')
    R1a = rpart(OA, '33k'); T1 = other(R1a, OA); R1b = part(T1, S, 'R')
    C1 = parts(T1, GND, '100n'); assert len(C1) == 3
    put(C2a, X + 7.2, Y + 2.2, 'U', S); put(R2i, X + 7.2, Y + 5.3, 'D', OA); put(C2b, X + 8.8, Y + 2.2, 'U', S)
    put(R1b, X + 10.4, Y + 2.2, 'U', S); put(R1a, X + 10.4, Y + 5.3, 'D', OA)
    for cap, y in zip(C1, (1.3, 3.7, 6.1)): put(cap, X + 13.6, Y + y, 'L', T1)
    for r in (C2a, C2b, R1b): q = pp(r, S); tr(S, [q, (q[0], Y + YS)])
    tr(N1, [pp(R2i, N1), pp(C2a, N1), pp(C2b, N1)])
    tr(T1, [pp(R1a, T1), pp(R1b, T1)]); tr(T1, [c(10.4, 3.75), c(12.125, 3.75)]); tr(T1, [pp(C1[0], T1), pp(C1[2], T1)])
    YA_ = 6.9                                             # high-pass output, from pin 2 under the IC
    tr(OA, [pp(U, '2'), c(-1.3, -0.635), c(-0.7, -0.035), c(-0.7, YA_ - 0.6), c(-0.1, YA_), c(10.4, YA_), pp(R1a, OA)])
    q = pp(R2i, OA); tr(OA, [q, (q[0], Y + YA_)])
    # ----- grounds of the 1206 capacitors: one bar, three vias
    tr(GND, [pp(C3a, GND), pp(C1[2], GND)], 0.4); tr(GND, [pp(C3b, GND), c(15.075, -1.0)], 0.4)
    for y in (-2.0, 2.5, 5.0): gv(c(16.6, y), c(15.075, y), 0.4)
    # ----- output: around the right-hand side and back along the bottom to the low-pass row below
    tr(OUT, [c(18.0, YO), c(18.0, 8.5), c(-11.6, 8.5)], 0.25)
    tr(sup, [pp(cdec, sup), c(2.475, -8.4)], 0.4)
    return dict(inp=pp(Ca, IN), vref=va, sup=c(2.475, -8.4), out=c(-11.6, 8.5), ca=c(-10.95, 0.635))

def lp_row(U, Y, IN, A, Bs, cdec, rout, sup=P24):
    c, OA, PA, PB, OB = common(U, Y, cdec, sup)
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

BL, BR, LTL, LTR = '/BUF_L', '/BUF_R', '/LT_L', '/LT_R'
EL = lt_row('U10', Y_LL, BL, 'C115', 'C109', P24)
ER = lt_row('U11', Y_LR, BR, 'C129', 'C123', P24B)
lp_row('U2', Y_WL, LTL, ('R3', 'R4', 'C2', 'C3', 'C4'), ('R5', 'R6', 'C5', 'C6', 'C7'), 'C30', 'R7')
lp_row('U4', Y_WR, LTR, ('R20', 'R21', 'C15', 'C16', 'C17'), ('R22', 'R23', 'C18', 'C19', 'C20'), 'C32', 'R24', P24B)
for net, e, r, y in ((LTL, EL, 'R3', Y_WL), (LTR, ER, 'R20', Y_WR)):       # equaliser output down to the low-pass input
    a = pp(r, net); tr(net, [e['out'], (e['out'][0], y - 0.4), (a[0] - 0.3, y + 0.635), a])
v3a, v3b, o3 = hp_row('U3', Y_TL, BL, ('C9', 'C10', 'R9', 'R10', 'R11'), ('C11', 'C12', 'R12', 'R13', 'R14'), 'C31')
v5a, v5b, o5 = hp_row('U5', Y_TR, BR, ('C22', 'C23', 'R26', 'R27', 'R28'), ('C24', 'C25', 'R29', 'R30', 'R31'), 'C33')
T_LL, T_LR, T_TL, T_TR = EL['inp'], ER['inp'], pp('C9', BL), pp('C22', BR)
YG = 111.4                        # +24V line in the gap between the woofer L rows and the tweeter rows

# ---------------------------------------------------------------- input jack, attenuator, buffer U1
CX, CY = 123.5, 110.0
place('J1', X0, CY, -90)
place('U1', CX, CY, -90)
PA1, PB1 = 'Net-(U1A-+)', 'Net-(U1B-+)'
NA, NB = 'Net-(C1-Pad2)', 'Net-(C14-Pad2)'      # behind the input capacitors, before the 2.2k series resistors
AL, AR, INL, INR = '/ATT_L', '/ATT_R', '/IN_L', '/IN_R'
XVL = 119.2                                      # VREF lane left of U1, between the pads of C75 and C76
p3, p5 = pp('U1', '3'), pp('U1', '5')
# L: C1 - R2 (to VREF) - R59 (2.2k) - pin 3, C75 (100p) from pin 3 to ground
put('R59', p3[0], CY - 5.3, 'D', PA1); tr(PA1, [p3, pp('R59', PA1)])
put('C75', XVL, CY - 4.475, 'R', PA1); tr(PA1, [pp('C75', PA1), pp('R59', PA1)])
gv((XVL - 0.775, CY - 5.9), pp('C75', GND))
put('R2', XVL + 0.825, CY - 7.6, 'L', VREF)
put('C1', XVL + 0.175, CY - 10.0, 'R', NA)
a = pp('R2', NA); tr(NA, [pp('C1', NA), a, (a[0] + 0.55, a[1]), pp('R59', NA)])
put('R1', pp('C1', AL)[0], CY - 12.8, 'D', AL); tr(AL, [pp('R1', AL), pp('C1', AL)])
gv((pp('R1', GND)[0], CY - 14.8), pp('R1', GND))
# R: mirror image below the IC
put('R60', p5[0], CY + 5.3, 'U', PB1); tr(PB1, [p5, pp('R60', PB1)])
put('C76', XVL, CY + 4.475, 'R', PB1); tr(PB1, [pp('C76', PB1), pp('R60', PB1)])
gv((XVL - 0.775, CY + 3.0), pp('C76', GND))
put('R19', p5[0] - 0.825, CY + 7.7, 'R', NB)
put('C14', p5[0] - 1.475, CY + 10.1, 'R', NB)
tr(NB, [pp('R60', NB), pp('R19', NB), pp('C14', NB)])
put('R18', pp('C14', AR)[0], CY + 12.9, 'U', AR); tr(AR, [pp('R18', AR), pp('C14', AR)])
gv((pp('R18', GND)[0], CY + 14.9), pp('R18', GND))
put('C29', CX + 1.905, CY + 5.3, 'U', P24)
tr(GND, [pp('U1', '4'), (CX - 1.905, CY - 1.4), (CX - 1.9, CY - 0.7)], 0.4); via(GND, (CX - 1.9, CY - 0.7))
tr(P24, [pp('U1', '8'), pp('C29', P24)], 0.4)
gv((CX + 1.905, CY + 7.2), pp('C29', GND), 0.4)
# buffered L to the woofer L row (top) and, hopping under the R line and the +24V line, to the tweeter L row
p1, p2, p6, p7 = (pp('U1', k) for k in '1267')
tr(BL, [(p2[0], CY - 3.25), (p1[0], CY - 3.25)], 0.3)
tr(BL, [p1, (p1[0], CY - 4.1), (128.2, CY - 4.1 - (128.2 - p1[0])), (128.2, T_LL[1] + 1.0), (T_LL[0], T_LL[1] + 0.2), T_LL], 0.3)
VA, VB = (127.2, CY - 2.4), (128.6, CY + 4.6)
tr(BL, [p1, VA], 0.3); via(BL, VA); via(BL, VB)
tr(BL, [VA, (127.2, CY + 3.2), VB], 0.3, Bk)
tr(BL, [VB, (128.6, CY + 5.4), (T_TL[0] - 1.99, T_TL[1]), T_TL], 0.3)
# buffered R to the woofer R row and the tweeter R row
tr(BR, [(p6[0], CY + 3.25), (p7[0], CY + 3.25)], 0.3)
tr(BR, [p7, (p7[0], CY + 3.2), (CX, CY + 3.85), (CX, CY + 8.0), (129.0, CY + 13.5), (129.0, T_TR[1] - 1.835), (130.835, T_TR[1]), T_TR], 0.3)
# ... and on down to the woofer R equaliser, hopping under the VREF line
YV = 138.6                        # VREF line below the tweeter R row
tr(BR, [(129.0, T_TR[1] - 1.835), (129.0, YV - 1.2)], 0.3); hop(BR, (129.0, YV - 1.2), (129.0, YV + 1.2))
tr(BR, [(129.0, YV + 1.2), (129.0, T_LR[1] - 0.6), (T_LR[0] - 0.3, T_LR[1]), T_LR], 0.3)

# slide switch at the left edge, lever sticking out; pole A (pads 1-4) = R channel on the front side,
# pole B (pads 5-8) = L channel, escaping on the back side through the gap between pads 1 and 2
SX, SY = 104.2, 127.5
place('SW1', SX, SY, -90)
A2, A3, B2, B3 = 'Net-(SW1-A2)', 'Net-(SW1-A3)', 'Net-(SW1-B2)', 'Net-(SW1-B3)'
put('R47', 109.2, 127.5, 'U', INR)              # 10k, straddles the ATT_R track
put('R46', 109.1, 130.6, 'U', A2)               # 5.6k
put('R45', 111.7, 131.425, 'L', A3)             # 5.6k to GND
tr(INR, [pp('SW1', '1'), (107.2, 123.5), (109.2, 125.5), pp('R47', INR)], 0.3)
tr(INR, [pp('J1', '3'), (110.9, 115.5), (110.9, 119.5), (106.9, 123.5), pp('SW1', '1')], 0.3)
tr(A2, [pp('SW1', '3'), (108.3, 129.5), pp('R46', A2), pp('R47', A2)], 0.3)
tr(A3, [pp('SW1', '4'), pp('R46', A3), pp('R45', A3)], 0.3)
gv((113.8, 131.425), pp('R45', GND))
put('R50', 113.6, 121.3, 'U', INL)              # 10k
put('R49', 113.6, 124.4, 'U', B2)               # 5.6k
put('R48', 113.6, 127.5, 'U', B3)               # 5.6k to GND, straddles the ATT_R track
gv((113.6, 129.6), pp('R48', GND))
tr(B2, [pp('R50', B2), pp('R49', B2)], 0.3); tr(B3, [pp('R49', B3), pp('R48', B3)], 0.3)
a = pp('C14', AR)
tr(AR, [pp('SW1', '2'), (117.3, 127.5), (117.3, a[1] + 1.4), (a[0] - 0.65, a[1] + 0.7), a], 0.25)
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
a = pp('C1', AL)
tr(AL, [(116.3, YB[AL]), (116.3, a[1] + 1.6), a], 0.25)
gv((SX + 2.6, SY - 6.15), pp('SW1', '9'))

# ---------------------------------------------------------------- tweeter level + buffer U6
C6X, C6Y = 157.0, 124.0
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
XSD = 177.2                        # amplifier enable line, left of the spine
YC7, YC8, YC12 = 89.0, 131.0, 173.0 # amplifier ICs: woofer L, tweeters, woofer R
put('R44', XSD, 81.5, 'R', PVCC)   # 10R from the top of the spine
tr(PVCC, [pp('R44', PVCC), (XS - 1.0, 81.5)], 0.6)
place('C27', 169.6, 74.5, 180)     # + (pad 1) right
YP = 80.0
JP = (174.3, YP)
tr(P24, [pp('R44', P24), (175.4, YP), JP], 0.5)
tr(P24, [JP, (174.3, 76.2), (173.4, 75.3), pp('C27', '1')], 0.5)
for q in ((164.3, 74.0), (164.3, 75.0)): via(GND, q)
tr(GND, [pp('C27', '2'), (164.3, 74.5)], 1.0); tr(GND, [(164.3, 74.0), (164.3, 75.0)], 0.6)
YF = Y_WL - 4.7                    # feed to the trunk: below the equaliser's output line, above the low-pass row
tr(P24, [JP, (174.3, YF), (XT + 1.15, YF), (XT, Y_WL - 3.55)], 0.5)
tr(P24, [JP, (162.4, YP)], 0.5)                                          # stub for the LED and the test point
neck(P24, XT, Y_WL - 3.55, YG, [Y_WL - 1.205], 0.5)                      # under R7
tr(P24, [(XT, Y_WL - 3.55), pp('C30', P24)], 0.4)
tr(P24, [JP, (174.3, 66.4), (EL['sup'][0], 66.4), EL['sup']], 0.5)       # along the top edge to the woofer L equaliser
# second filter (10R + 100u) for the op-amps of the woofer R chain, taken from the spine next to them
YB = 150.0
put('R105', XSD, YB, 'R', PVCC); tr(PVCC, [pp('R105', PVCC), (XS - 1.0, YB)], 0.6)
place('C130', 169.2, YB, 180)      # + (pad 1) right
tr(P24B, [pp('R105', P24B), pp('C130', '1')], 0.5)
for q in ((163.9, YB - 0.5), (163.9, YB + 0.5)): via(GND, q)
tr(GND, [pp('C130', '2'), (163.9, YB)], 1.0); tr(GND, [(163.9, YB - 0.5), (163.9, YB + 0.5)], 0.6)
tr(P24B, [(173.6, YB), (173.6, ER['sup'][1] + 0.4), (ER['sup'][0], ER['sup'][1] + 0.4), ER['sup']], 0.5)
YFB = Y_WR - 4.7
tr(P24B, [pp('C130', '1'), (pp('C130', '1')[0], YFB), (XT + 1.15, YFB), (XT, Y_WR - 3.55), pp('C32', P24B)], 0.5)
tr(P24, [(XT, YG), (128.4, YG), (126.9, YG + 1.5), (126.9, YG + 2.5), (126.275, YG + 3.125), pp('C29', P24)], 0.6)
a = pp('C31', P24); tr(P24, [(a[0] + 2.05, YG), a], 0.4)
tr(P24, [(XT, YG), (158.0, YG), (160.35, 113.75), (161.6, 113.75)], 0.5)
tr(P24, [(161.6, 113.75), (161.6, C6Y - 5.6)], 0.4)                      # under R16 and R52 into the U6 pocket
tr(P24, [(161.6, C6Y - 5.6), (161.6, C6Y - 2.1)], 0.25); tr(P24, [(161.6, C6Y - 2.1), (161.6, C6Y - 0.5)], 0.4)
a = pp('C33', P24)
tr(P24, [(161.6, C6Y - 0.5), (160.5, C6Y + 0.6), (154.3, C6Y + 0.6), (153.7, C6Y + 1.2), (153.7, C6Y + 2.6), (152.85, a[1]), a], 0.4)
tr(P24, [(160.5, C6Y + 0.6), (160.5, C6Y + 1.6), pp('C34', P24)], 0.4)
put('R36', 164.0, C6Y - 1.5, 'U', P24); put('R37', 164.0, C6Y + 1.6, 'U', VREF)
tr(P24, [pp('R36', P24), (162.9, C6Y - 1.7), (161.6, C6Y - 1.7)], 0.4)
# power LED on the trunk
put('R35', 162.4, YP - 1.6, 'D', P24); put('D2', 162.4, YP - 4.8, 'D', 'Net-(D2-A)')
tr(P24, [pp('R35', P24), (162.4, YP)], 0.3)
tr('Net-(D2-A)', [pp('R35', 'Net-(D2-A)'), pp('D2', 'Net-(D2-A)')])
gv((162.4, YP - 7.2), pp('D2', GND))

# ---------------------------------------------------------------- VREF
vj = (164.0, C6Y + 0.05)
place('C28', 169.9, vj[1], 0)      # + (pad 1) left, between the two tweeter output pairs
tr(VREF, [pp('R36', VREF), pp('R37', VREF)], 0.4); tr(VREF, [vj, pp('C28', '1')], 0.5)
tr(GND, [pp('R37', GND), pp('C34', GND)], 0.3)
g = pp('C28', '2')
for q in ((g[0], g[1] - 1.6), (g[0], g[1] + 1.6)): via(GND, q)
tr(GND, [(g[0], g[1] - 1.6), (g[0], g[1] + 1.6)], 0.8)
put('C77', 166.2, C6Y + 4.75, 'L', VREF)                                  # 1u ceramic beside C28
tr(VREF, [(165.1, C6Y + 3.0), pp('C77', VREF)], 0.3)
gv((168.3, C6Y + 3.4), pp('C77', GND))
# branch 1: hop under the +24V drop, through the U6 channel to RV1 and the tweeter L row
V1, V2 = (160.55, C6Y - 1.0), (162.55, C6Y - 0.8)
via(VREF, V1); via(VREF, V2)
tr(VREF, [pp('R36', VREF), V2], 0.3); tr(VREF, [V2, V1], 0.3, Bk)
xv = pp('R15', VREF)[0]
YV1 = C6Y + 1.0
tr(VREF, [V1, (160.15, C6Y - 0.6), (xv, C6Y - 0.6)], 0.3)
r3 = pp('RV1', '3')
tr(VREF, [v3a, (v3a[0], YV1), (xv, YV1), (xv, r3[1] + 0.7), (xv + 0.7, r3[1]), r3], 0.3)
tr(VREF, [v3b, (v3b[0], YV1)], 0.3)
# branch 2: under R33 and R53 to RV2, the tweeter R row and, along the bottom, U1
tr(VREF, [(165.1, vj[1]), (165.1, C6Y + 3.0), (164.6, C6Y + 3.5), (161.6, C6Y + 3.5), (161.6, C6Y + 9.7), (pp('R32', VREF)[0], C6Y + 9.7), pp('R32', VREF)], 0.3)
r3 = pp('RV2', '3'); tr(VREF, [r3, (r3[0], C6Y + 9.7)], 0.3)
xr = pp('R32', VREF)[0]; a = pp('R19', VREF)
tr(VREF, [(xr, C6Y + 9.7), (xr, YV - 0.6), (xr - 0.6, YV), (a[0] + 0.6, YV), (a[0], YV - 0.6), a], 0.3)
tr(VREF, [v5a, (v5a[0], YV)], 0.3); tr(VREF, [v5b, (v5b[0], YV)], 0.3)
b = pp('R2', VREF)
tr(VREF, [a, (XVL, a[1] - 0.75), b], 0.2)                                 # up the lane left of U1, between the pads of C76 and C75
tr(VREF, [b, (XVL, EL['vref'][1]), (126.8, EL['vref'][1])], 0.2)             # on up to the woofer L equaliser, under C1
hop(VREF, (126.8, EL['vref'][1]), (129.6, EL['vref'][1])); tr(VREF, [(129.6, EL['vref'][1]), EL['vref']], 0.3)   # under the buffered L line
tr(VREF, [(ER['ca'][0], YV), (ER['ca'][0], ER['vref'][1]), ER['vref']], 0.2)   # down to the woofer R equaliser, under its input capacitor
put('C78', a[0] + 0.775, CY + 16.5, 'L', VREF); gv((a[0] + 3.1, CY + 16.5), pp('C78', GND))   # 100n at U1, on the lane
put('C79', xv - 1.6, C6Y - 0.6, 'R', VREF); tr(VREF, [pp('C79', VREF), (xv, C6Y - 0.6)], 0.3); gv((xv - 3.8, C6Y - 0.6), pp('C79', GND))      # 100n at RV1
put('C80', xr + 2.2, C6Y + 10.6, 'L', VREF)                                               # 100n at RV2
tr(VREF, [pp('C80', VREF), (xr, C6Y + 10.6)], 0.3); gv((xr + 4.4, C6Y + 10.6), pp('C80', GND))

# ---------------------------------------------------------------- supply monitor and enable delay (U9)
DRV, VIN = '/SDZ_DRV', '/VIN'
VCC9, IN9, CD9 = 'Net-(U9-EN)', 'Net-(U9-IN)', 'Net-(U9-CDELAY)'
place('U9', 171.5, 107.0, 0)
q1, q2, q3, q4, q5, q6 = (pp('U9', k) for k in '123456')
put('R69', XSD, q4[1], 'R', PVCC); tr(PVCC, [pp('R69', PVCC), (XS - 1.0, q4[1])], 0.6)      # pull-up, straddles the enable line
tr(DRV, [q4, pp('R69', DRV), (XSD, q4[1])])
put('R61', XSD, 105.8, 'R', PVCC); tr(PVCC, [pp('R61', PVCC), (XS - 1.0, 105.8)], 0.6)      # 1k supply filter
put('C81', 174.5, 106.2, 'D', VCC9)
tr(VCC9, [q5, pp('C81', VCC9), (175.5, 106.6), pp('R61', VCC9)])
tr(VCC9, [q5, (171.5, q5[1]), (171.5, q1[1]), q1])                                           # EN to VCC under the package
gv((174.5, 104.2), pp('C81', GND))
put('C89', q6[0], 103.7, 'D', CD9); tr(CD9, [q6, pp('C89', CD9)])                            # delay capacitor: short, nothing else on the node
gv((q6[0], 101.7), pp('C89', GND))
put('C82', 168.6, 107.2, 'D', IN9); put('R63', 167.0, 107.2, 'D', IN9)
tr(IN9, [q3, pp('C82', IN9), pp('R63', IN9)])
tr(GND, [q2, (169.5, q2[1]), (169.1, 106.5), pp('C82', GND), pp('R63', GND)])
gv((167.8, 105.0), (167.8, pp('C82', GND)[1]))
put('R64', 171.5, 109.7, 'L', IN9)                                                           # hysteresis
tr(IN9, [q3, pp('R64', IN9)]); tr(DRV, [q4, pp('R64', DRV)])
put('R62', 167.8, 109.8, 'L', IN9); tr(IN9, [pp('R63', IN9), pp('R62', IN9)])
# enable line: under the spine at each end, then 100k in series to the SDZ pin of each IC
SDW, SDT, SDR = '/SDZ_WL', '/SDZ_T', '/SDZ_WR'
HW, HT, HR = (XSD, 82.9), (XSD, 122.6), (XSD, 164.6)
tr(DRV, [HW, HR])

# ---------------------------------------------------------------- power amplifiers
XI = 195.5                         # IC column
YA = -0.325                        # the L channel pins mirror the R channel pins about this local y
XL = 18.5                          # inductor column (local)
XLP = 21.5                         # inductor column of the paralleled (PBTL) outputs: larger parts
XC = XL + 5.7                      # output filter capacitors (local)
XZ = XC + 3.3                      # pads for a series R-C across the speaker terminal (local)
XJ = X1 - 4.9                      # speaker terminal pins (absolute)
XHL, XHR = 176.2, XI - 11.2        # signal hops under the spine: via columns
XSY = XI - 12.15                   # SYNC line, right of the spine
YR1, YR2, YL1, YL2 = -5.3, -3.2, 5.56, 7.6      # input rows (local y): R+, R return, L+, L return
YSD, YFL, YSY = -8.85, -7.2, 9.4                # SDZ row, FAULTZ row, SYNC row
HOPL = {}                          # left via of a hop, when it is not at (XHL, row)

def amp(U, yc, far, in_r, ref_r, in_l, ref_l, sdz, flt, hsd, own):
    """far: 'top' / 'bottom' = that end of the package is fed from the end of the spine and carries the bulk capacitor.
    in_l = None: mono PBTL, both bridges paralleled at the pins (in_r / ref_r are then the nets behind pins 4 / 5)."""
    pbtl = in_l is None
    L = lambda x, y: (XI + x, yc + y)
    n = lambda pin: net_of(U, str(pin))
    place(U, XI, yc, 0)
    py = lambda k: (-4.875 + 0.65 * (k - 1)) if k <= 16 else (4.875 - 0.65 * (k - 17))
    pin = lambda k: L(-3.65, py(k))
    def hopin(net, y): hop(net, HOPL.get(net, (XHL, yc + y)), L(-11.2, y))
    for k in (1, 9, 12, 13, 14, 15) + ((10, 11) if pbtl else ()): tr(GND, [L(-3.65, py(k)), L(-2.2, py(k))], 0.3)
    for k in (22, 25, 28): tr(GND, [L(3.65, py(k)), L(2.2, py(k))], 0.3)
    # ----- SDZ (pin 2): 10n at the pin, then left along the top row to the hop under the spine
    cs = part(sdz, GND); put(cs, XI - 3.3, yc + YSD, 'L', sdz)
    rs = part(sdz, DRV); put(rs, XI - 9.0, yc + YSD, 'R', sdz)
    tr(sdz, [pin(2), L(-4.9, py(2)), L(-4.9, YSD + 0.4), L(-5.3, YSD), pp(rs, sdz)])
    tr(DRV, [pp(rs, DRV), L(-11.2, YSD)])
    tr(sdz, [L(-4.9, YSD + 0.4), L(-4.5, YSD), pp(cs, sdz)])
    tr(GND, [pp(cs, GND), L(0.3, YSD)], 0.5)
    hop(DRV, hsd, L(-11.2, YSD))
    # ----- FAULTZ (pin 3): LED to PVCC (pad on the spine), and pads for a 0R link to SDZ
    r0 = part(flt, sdz); put(r0, XI - 6.6, yc + (YSD + YFL) / 2, 'U', sdz)
    led = [x for x in FP if x.startswith('D') and flt in nets_of(x)][0]; put(led, XI - 9.1, yc + YFL, 'R', flt)
    na = other(led, flt); rl = part(na, PVCC); put(rl, XI - 12.15, yc + YFL, 'R', na)
    tr(flt, [pin(3), L(-5.4, py(3)), L(-5.4, YFL + 0.4), L(-5.8, YFL), pp(r0, flt), pp(led, flt)])
    tr(na, [pp(led, na), pp(rl, na)]); tr(PVCC, [pp(rl, PVCC), (XS + 1.0, yc + YFL)], 0.5)
    # ----- R input (pin 4) and its return (pin 5)
    cin = part(in_r, n(4)); put(cin, XI - 9.2, yc + YR1, 'R', n(4))
    tr(n(4), [pin(4), L(-5.9, py(4)), L(-5.9, YR1 + 0.4), L(-6.3, YR1), pp(cin, n(4))])
    tr(in_r, [pp(cin, in_r), L(-11.2, YR1)]); hopin(in_r, YR1)
    cg = part(ref_r, n(5)); put(cg, XI - 9.2, yc + YR2, 'R', n(5))
    tr(n(5), [pin(5), L(-6.4, py(5)), L(-6.4, YR2 + 0.4), L(-6.8, YR2), pp(cg, n(5))])
    tr(ref_r, [pp(cg, ref_r), L(-11.2, YR2)]); hopin(ref_r, YR2)
    # ----- PLIMIT (pin 6): divider from GVDD (pin 7) with 1u; gain resistor(s) on pin 8
    PL, GV, gain = n(6), n(7), n(8)
    rup = part(PL, GV); put(rup, XI - 7.4, yc - 0.65, 'U', PL)
    tr(PL, [pin(6), L(-7.4, py(6)), pp(rup, PL)])
    cpl = part(PL, GND, 'C'); put(cpl, XI - 9.7, yc - 1.4, 'R', PL)
    rdn = part(PL, GND, 'R'); put(rdn, XI - 9.7, yc + 0.16, 'R', PL)
    tr(PL, [pp(rup, PL), pp(cpl, PL), pp(rdn, PL)])
    gv(L(-11.45, -0.6), pp(cpl, GND)); tr(GND, [L(-11.45, -0.6), pp(rdn, GND)], 0.3)
    cv = part(GND, GV, 'C'); put(cv, XI - 9.95, yc + 1.96, 'R', GV)
    tr(GV, [pin(7), L(-6.2, py(7)), L(-6.7, -0.475), L(-6.7, 0.0), pp(rup, GV)])
    tr(GV, [pp(rup, GV), L(-7.4, 1.6), L(-7.76, 1.96), pp(cv, GV)])
    rg = part(GND, gain, 'R'); put(rg, XI - 9.7, yc + 3.76, 'R', gain)
    gv(L(-11.45, 3.0), pp(rg, GND)); tr(GND, [L(-11.45, 3.0), pp(cv, GND)], 0.3)
    r2 = [x for x in FP if x.startswith('R') and nets_of(x) == {gain, GV}]
    if r2: put(r2[0], XI - 7.4, yc + 2.925, 'U', GV)
    tr(gain, [pin(8), L(-5.9, py(8)), L(-5.9, 3.35), L(-6.3, 3.75), pp(rg, gain)])
    # ----- L input (pin 10) and its return (pin 11); in PBTL both pins are grounded above
    if not pbtl:
        cin = part(in_l, n(10)); put(cin, XI - 9.2, yc + YL1, 'R', n(10))
        tr(n(10), [pin(10), L(-5.4, py(10)), L(-5.4, YL1 - 0.4), L(-5.8, YL1), pp(cin, n(10))])
        tr(in_l, [pp(cin, in_l), L(-11.2, YL1)]); hopin(in_l, YL1)
        cg = part(ref_l, n(11)); put(cg, XI - 9.2, yc + YL2, 'R', n(11))
        tr(n(11), [pin(11), L(-4.9, py(11)), L(-4.9, YL2 - 0.4), L(-5.3, YL2), pp(cg, n(11))])
        tr(ref_l, [pp(cg, ref_l), L(-11.2, YL2)]); hopin(ref_l, YL2)
    # ----- SYNC (pin 16) leaves under the end of the package; the clock master has a series resistor
    ns = n(16)
    if ns != '/SYNC':
        rs = part(ns, '/SYNC'); put(rs, XI - 7.0, yc + YSY, 'R', ns)
        tr(ns, [pin(16), L(-3.65, YSY - 0.6), L(-4.25, YSY), pp(rs, ns)]); tr('/SYNC', [pp(rs, '/SYNC'), (XSY, yc + YSY)])
    else:
        tr('/SYNC', [pin(16), L(-3.65, YSY - 0.6), L(-4.25, YSY), (XSY, yc + YSY)])

    # ----- right side: two bridge outputs, mirrored about YA
    # Coordinates are (x, d): d is the distance from the line y = YA, growing towards the supply end of the package.
    # Each output has pads for a snubber (R + C to ground) in the pocket between the two outputs, 4 to 5 mm of
    # track from the pin; the capacitors' ground goes straight down to the back side.
    # PBTL: the two outputs of a bridge are one net. The outer one climbs the riser, the inner one runs straight out,
    # and both end on the same pad of one large inductor. Upper bridge (pins 29, 27) = speaker +, lower (23, 21) = -.
    for s, po, bo, pi, bi in ((-1, 29, 30, 27, 26), (1, 21, 20, 23, 24)) if pbtl else ():
        D = lambda x, d: L(x, YA + s * d)
        N, nbo, nbi = n(po), n(bo), n(bi); assert n(pi) == N
        out_ = 'U' if s < 0 else 'D'                         # away from the centre line
        tr(N, [L(3.65, py(po)), D(4.75, 2.6), D(6.9, 2.6), D(6.9, 3.2)], 0.4)
        tr(N, [D(4.75, 2.525), D(6.9, 2.525)], 0.7)
        tr(N, [D(6.9, 3.2), D(6.9, 7.6)], 1.2)
        tr(N, [D(6.9, 7.6), D(XLP - 5.3, 7.6)], 1.5)
        cb = part(N, nbo); put(cb, *D(6.1, 3.575), 'L', nbo)
        tr(nbo, [L(3.65, py(bo)), D(4.9, 3.25), pp(cb, nbo)])
        tr(N, [L(3.65, py(pi)), D(4.9, 1.3), D(4.9, 1.5)], 0.4)
        tr(N, [D(4.9, 1.5), D(10.9, 1.5)], 0.8)
        tr(N, [D(10.9, 1.5), D(13.6, 1.5), D(XLP - 5.3, 4.1), D(XLP - 5.3, 6.0)], 1.2)
        cb = part(N, nbi)
        if s < 0:
            put(cb, XI + 6.1, yc - 0.5, 'L', nbi)
            tr(nbi, [L(3.65, py(bi)), L(4.6, py(bi)), L(5.0, -0.6), pp(cb, nbi)])
            tr(N, [pp(cb, N), L(6.875, -1.6)], 0.4)
        else:
            put(cb, XI + 9.15, yc - 0.2, 'L', nbi)
            tr(nbi, [L(3.65, py(bi)), L(7.5, py(bi)), L(7.9, -0.075), pp(cb, nbi)])
            q = pp(cb, N); tr(N, [q, (q[0], yc + YA + 1.5)], 0.4)
        # snubber pads (R 0805 + C 0603) in the pocket between the riser and the inductor
        r = [x_ for x_ in FP if fp_is(x_, 'R_0805_2012Metric') and N in nets_of(x_)][0]
        mid = other(r, N); c = part(mid, GND)
        put(r, *D(9.4, 5.3), out_, N); put(c, *D(12.0, 4.3875), 'L', mid)
        tr(N, [pp(r, N), D(9.4, 7.6)], 0.8); tr(mid, [pp(r, mid), pp(c, mid)], 0.4)
        pv(D(12.775, 2.85), pp(c, GND), 0.5)
        # inductor, filter capacitor
        ind = [x for x in FP if x.startswith('L') and N in nets_of(x)][0]
        yL = YA + s * 7.6
        put(ind, XI + XLP, yc + yL, 'L', N)
        spk = other(ind, N); cf = part(spk, GND, 'C')
        put(cf, XI + XLP + 9.0, yc + yL - s * 0.95, out_, spk)
        pv(L(XLP + 9.0, yL - s * 3.05), pp(cf, GND), 0.8)
        J = [x for x in FP if x.startswith('J') and spk in nets_of(x)][0]
        if s < 0:
            assert net_of(J, '2') == spk; place(J, XJ, yc + YA + 2.5, 90)
        q = pp(J, '2' if s < 0 else '1')
        tr(spk, [L(XLP + 5.3, yL), (XJ - abs(q[1] - yc - yL), yc + yL), q], 2.0)
    if pbtl: tr(GND, [L(XLP + 9.0, YA - 4.55), L(XLP + 9.0, YA + 4.55)], 0.8)

    for s, po, bo, pi, bi in ((-1, 29, 30, 27, 26), (1, 21, 20, 23, 24)) if not pbtl else ():
        D = lambda x, d: L(x, YA + s * d)
        in_ = 'D' if s < 0 else 'U'                          # towards the centre line
        def snubber(net, xr, dr, rdir, tap, w):
            """R (0805) at (xr, dr) with its `net` pad facing rdir, then C (0603) to the ground bar at x = 12.425"""
            r = [x_ for x_ in FP if fp_is(x_, 'R_0805_2012Metric') and net in nets_of(x_)][0]
            mid = other(r, net); c = part(mid, GND)
            put(r, *D(xr, dr), rdir, net); put(c, *D(11.65, dc[net]), 'L', mid)
            tr(net, [tap, pp(r, net)], w); tr(mid, [pp(r, mid), pp(c, mid)], 0.4)
            return pp(c, GND)
        no, nbo, ni_, nbi = n(po), n(bo), n(pi), n(bi)
        dc = {no: 5.45, ni_: 3.6125}
        # outer output: out of the pin, up the riser at x = 6.9, across to the outer inductor
        tr(no, [L(3.65, py(po)), D(4.75, 2.6), D(6.9, 2.6), D(6.9, 3.2)], 0.4)
        tr(no, [D(4.75, 2.525), D(6.9, 2.525)], 0.7)
        tr(no, [D(6.9, 3.2), D(6.9, 11.4)], 1.2)
        tr(no, [D(6.9, 11.4), D(XL - 3.025, 11.4)], 1.5)
        cb = part(no, nbo); put(cb, *D(6.1, 3.575), 'L', nbo)
        tr(nbo, [L(3.65, py(bo)), D(4.9, 3.25), pp(cb, nbo)])
        g1 = snubber(no, 8.3125, 5.45, 'L', D(6.9, 5.45), 0.8)
        # inner output: straight out at d = 1.5, then up into the inner inductor
        tr(ni_, [L(3.65, py(pi)), D(4.9, 1.3), D(4.9, 1.5)], 0.4)
        tr(ni_, [D(4.9, 1.5), D(10.9, 1.5)], 0.8)
        tr(ni_, [D(10.9, 1.5), D(XL - 5.3, 1.5), D(XL - 3.025, 3.775)], 1.2)
        cb = part(ni_, nbi)
        if s < 0:
            put(cb, XI + 6.1, yc - 0.5, 'L', nbi)
            tr(nbi, [L(3.65, py(bi)), L(4.6, py(bi)), L(5.0, -0.6), pp(cb, nbi)])
            tr(ni_, [pp(cb, ni_), L(6.875, -1.6)], 0.4)
        else:
            put(cb, XI + 9.15, yc - 0.2, 'L', nbi)
            tr(nbi, [L(3.65, py(bi)), L(7.5, py(bi)), L(7.9, -0.075), pp(cb, nbi)])
            q = pp(cb, ni_); tr(ni_, [q, (q[0], yc + YA + 1.5)], 0.4)
        g2 = snubber(ni_, 8.7, 2.7, in_, D(8.7, 1.5), 0.8)
        tr(GND, [g2, g1], 0.8); pv(D(12.425, 6.9), g1); pv(D(13.6, 4.5), D(12.425, 4.5))
        # inductors, filter capacitors, terminal
        ycen = YA + s * 7.6
        pair = {}
        for nn, yL in ((no, YA + s * 11.4), (ni_, YA + s * 3.8)):
            ind = [x for x in FP if x.startswith('L') and nn in nets_of(x)][0]
            put(ind, XI + XL, yc + yL, 'L', nn)
            spk = other(ind, nn)
            d = 1 if ycen > yL else -1
            cf = part(spk, GND, 'C')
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
            tr(pair[yL], [L(XL + 3.025, yL), L(XZ + 1.9, yL), (XI + XZ + 1.9 + abs(q[1] - yc - yL), q[1]), q], 1.5)
        # series R-C across the terminal (pads only): two 1210 parts end to end between the two speaker tracks
        zr = [x for x in FP if fp_is(x, 'R_1210_3225Metric') and nets_of(x) & set(pair.values())]
        if zr:
            r = zr[0]; ya = [y for y in pair if pair[y] in nets_of(r)][0]; yb = yu + yl - ya
            mid = other(r, pair[ya]); c = part(mid, pair[yb]); sg = 1 if yb > ya else -1
            put(r, XI + XZ, yc + ya + sg * 1.475, 'U' if sg > 0 else 'D', pair[ya])
            put(c, XI + XZ, yc + yb - sg * 1.475, 'D' if sg > 0 else 'U', pair[yb])
            tr(mid, [pp(r, mid), pp(c, mid)], 1.0)

    # ----- supply ends: ceramics from the PVCC pins straight to a ground tongue of the thermal pad
    ends = {}
    for s, pins, caps in ((-1, (31, 32), ('1n', '100n')), (1, (19, 18, 17), ('1n', '100n', '1u'))):
        isfar = far == ('top' if s < 0 else 'bottom')
        bridge = isfar or U == 'U7'      # 10u bridges from the tongue to the PVCC branch beyond it; the other inner ends have no branch there
        tr(PVCC, [L(3.65, py(pins[0])), L(3.65, py(pins[-1]))], 0.4)
        tr(PVCC, [L(3.75, s * 4.65 if s < 0 else 4.0), L(3.75, s * 5.6)], 1.3)
        rows = [6.65, 8.25, 10.1][:len(caps)]
        vals = list(caps)
        if not bridge: rows.append(rows[-1] + (2.3 if len(caps) == 3 else 2.0)); vals.append('10u')
        tip = rows[-1] + 0.1
        tr(GND, [L(1.0, s * 4.6), L(1.0, s * tip)], 2.4)
        for val, r in zip(vals, rows):
            c = [x for x in own if COMP[x]['value'] == val and x not in PLACED][0]
            put(c, XI + {'1u': 2.6, '10u': 2.45}.get(val, 2.575), yc + s * r, 'R', PVCC)
        if not bridge: tr(PVCC, [L(4.25, s * 5.9), L(4.25, s * (tip + 0.3))], 2.6)
        for q in ((0.5, s * 6.9), (0.5, s * 8.2)): via(GND, L(*q))
        ybr = s * (11.2 if len(caps) == 2 else 13.1)
        if bridge:
            c = [x for x in own if COMP[x]['value'] == '10u' and x not in PLACED][0]
            put(c, XI - 0.5, yc + s * (tip + 1.75), 'D' if s > 0 else 'U', PVCC)
            tr(GND, [L(1.0, s * (tip - 0.5)), L(-0.5, s * (tip + 0.275))], 1.2)
            tr(PVCC, [pp(c, PVCC), L(-0.5, s * (tip + 3.7))], 1.0)
        if isfar:                        # far end: branch to the spine and its own bulk capacitor
            tr(PVCC, [L(4.25, s * 5.9), L(4.25, ybr)], 2.6)
            tr(PVCC, [L(4.25, ybr), (XS, yc + ybr)], 2.5)
            cb = [x for x in own if COMP[x]['value'] == '470u'][0]
            place(cb, XS, yc + ybr + s * 4.0, 90 if s < 0 else 270)
            g = pp(cb, '2')
            for dy in (-1.2, 1.2):
                pv((g[0] - 2.3, g[1] + dy)); pv((g[0] + 2.3, g[1] + dy))
                tr(GND, [(g[0] - 2.3, g[1] + dy), (g[0] + 2.3, g[1] + dy)], 1.0)
            ends['top' if s < 0 else 'bottom'] = yc + ybr
        else:
            ends['top' if s < 0 else 'bottom'] = yc + s * 5.9
    return ends

# crossover outputs to the amplifier inputs. Each output travels as a pair with its return, which is tied to
# ground through 470R next to the source, so the amplifier's differential input sees the crossover's ground.
OWL, OWR, OTL, OTR = '/OUT_WL', '/OUT_WR', '/OUT_TL', '/OUT_TR'
RWL, RWR, RTL, RTR = '/REF_WL', '/REF_WR', '/REF_TL', '/REF_TR'
HOPL[RTL] = (175.2, YC8 + YR2)     # the tweeter L pair comes straight down; its return gets its own via column
# woofer amplifiers: the return is on pin 4 (RINP) and the signal on pin 5 (RINN), which undoes the inversion of the equaliser
e7 = amp('U7', YC7, 'top', RWL, OWL, None, None, SDW, '/FLT_WL', HW, ['C59', 'C60', 'C61', 'C62', 'C63', 'C64', 'C87', 'C88'])
e8 = amp('U8', YC8, None, OTL, RTL, OTR, RTR, SDT, '/FLT_T', HT, ['C40', 'C41', 'C42', 'C43', 'C44', 'C45', 'C85', 'C86'])
e12 = amp('U12', YC12, 'bottom', RWR, OWR, None, None, SDR, '/FLT_WR', HR, ['C133', 'C134', 'C135', 'C136', 'C137', 'C138', 'C139', 'C140'])
# the return resistor sits above its output line, so that the pair reaches the amplifier in pin order without crossing
put('R51', 160.5, Y_WL - 2.6, 'R', RWL); gv((158.6, Y_WL - 2.6), pp('R51', GND))
put('R54', 160.5, Y_WR - 2.6, 'R', RWR); gv((158.6, Y_WR - 2.6), pp('R54', GND))
put('R52', 161.6, C6Y - 3.0, 'R', RTL); gv((159.95, C6Y - 1.8), pp('R52', GND))
put('R53', 161.6, C6Y + 6.1, 'R', RTR); gv((159.8, C6Y + 6.1), pp('R53', GND))
def pair_w(out, r_out, ref, r_ref, yc):
    a = pp(r_ref, ref); y = yc + YR1; tr(ref, [a, (XHL - abs(a[1] - y), a[1]), (XHL, y)], 0.3)
    a = pp(r_out, out); y = yc + YR2; tr(out, [a, (XHL - abs(a[1] - y), a[1]), (XHL, y)], 0.3)
pair_w(OWL, 'R7', RWL, 'R51', YC7)
pair_w(OWR, 'R24', RWR, 'R54', YC12)
a = pp('R16', OTL); tr(OTL, [a, (175.0, a[1]), (XHL, a[1] + 1.2), (XHL, YC8 + YR1)], 0.3)
a = pp('R52', RTL); h = HOPL[RTL]; tr(RTL, [a, (a[0] + 0.9, a[1] - 0.9), (h[0] - 0.9, a[1] - 0.9), (h[0], a[1]), h], 0.3)
a = pp('R33', OTR); y = YC8 + YL1; tr(OTR, [a, (a[0] + 1.4, a[1] + 1.4), (XHL - (y - a[1] - 1.4), a[1] + 1.4), (XHL, y)], 0.3)
a = pp('R53', RTR); y = YC8 + YL2; tr(RTR, [a, (a[0] + 0.9, a[1] + 0.9), (XHL - (y - a[1] - 0.9), a[1] + 0.9), (XHL, y)], 0.3)

# supply: jack -> fuse -> D1 || D8 -> C74 -> strip between U7 and U8 -> branch -> spine -> far ends of U7 and U12;
# a second strip joins U8 and U12, with its own branch to the spine and the bulk capacitor of U8 (C40)
YJ = 110.1
XM = XI + 4.25                     # PVCC strips joining the facing ends of neighbouring ICs
YMB = 102.3                        # branch from the upper strip to the spine
YMB2 = 146.7                       # branch from the lower strip to the spine
YC40 = 153.65
VJ = net_of('J4', '1')             # jack side of the fuse
XE = X1 - 227.0                    # the jack, the fuse and the diode sit at the right edge
place('J4', XE + 213.25, YJ, 180)
put('F1', XE + 210.35, YJ, 'U', VJ)
place('D1', XE + 205.6, YJ, 0)     # K (pad 1) left
place('C74', XI + 0.25, YJ, 180)   # + (pad 1) right, on the strip
j = pp('J4', '1'); f1 = pp('F1', VJ)
tr(VJ, [j, (j[0], f1[1]), f1], 1.2)
tr(VIN, [pp('F1', VIN), (XE + 208.6, 110.6), pp('D1', '2')], 1.0)
place('D8', XE + 205.6, YJ - 3.8, 0)                                       # second diode, in parallel above D1
tr(PVCC, [pp('D8', '1'), pp('D1', '1')], 2.0); tr(VIN, [pp('D8', '2'), pp('D1', '2')], 1.0)
tr(PVCC, [pp('D1', '1'), (XM, YJ)], 3.2)
tr(PVCC, [(XM, e7['bottom']), (XM, e8['top'])], 2.6)
tr(PVCC, [(XM, YMB), (XS, YMB)], 3.0)
tr(PVCC, [(XM, e8['bottom']), (XM, e12['top'])], 2.6)
tr(PVCC, [(XM, YMB2), (XS, YMB2)], 3.0)
tr(PVCC, [(XS, e7['top']), (XS, e12['bottom'])], 4.0)
place('C40', XI + 0.25, YC40, 180)  # + (pad 1) right, on the lower strip
for cap in ('C74', 'C40'):
    g = pp(cap, '2')
    for q in ((g[0] - 2.9, g[1] - 0.9), (g[0] - 2.9, g[1] + 0.9), (g[0], g[1] - 2.2), (g[0], g[1] + 2.2)): pv(q, g, 1.0)
for q in ((XE + 219.5, YJ + 3.5), (XE + 221.8, YJ), (XE + 219.4, YJ - 4.8)): pv(q)
tr(GND, [(XE + 219.5, YJ), (XE + 219.5, YJ + 3.5)], 1.2); tr(GND, [(XE + 219.5, YJ), (XE + 221.8, YJ)], 1.2); tr(GND, [(XE + 216.2, YJ - 4.8), (XE + 219.4, YJ - 4.8)], 1.2)
# the monitor's sense line: from the diode's anode, under the strip, along the gap between the ICs, under the spine
put('R55', XE + 207.5, 114.1, 'U', VIN); gv((XE + 207.5, 116.6), pp('R55', GND))            # bleeder
YS = 116.6
tr(VIN, [pp('F1', VIN), (XE + 209.3, 112.6), (XE + 208.4, 112.6), pp('R55', VIN)], 0.3)
tr(VIN, [pp('R55', VIN), (XE + 206.7, 112.3), (201.9, 112.3)], 0.25)
hop(VIN, (201.9, 112.3), (197.6, YS))
tr(VIN, [(197.6, YS), (184.9, YS)], 0.25)
hop(VIN, (184.9, YS), (XHL, YS))
tr(VIN, [(XHL, YS), (XHL, 111.3), (175.6, 110.7), (169.5, 110.7), pp('R62', VIN)], 0.25)

# SYNC, right of the spine; it hops under both branches
tr('/SYNC', [(XSY, YC7 + YSY), (XSY, YMB - 2.2)]); hop('/SYNC', (XSY, YMB - 2.2), (XSY, YMB + 2.2))
tr('/SYNC', [(XSY, YMB + 2.2), (XSY, YMB2 - 2.2)]); hop('/SYNC', (XSY, YMB2 - 2.2), (XSY, YMB2 + 2.2))
tr('/SYNC', [(XSY, YMB2 + 2.2), (XSY, YC12 + YSY)])

# ---------------------------------------------------------------- test points
TPS = {}
def tp(net, x, y, frm=None, w=0.3):
    r = [k for k in FP if k.startswith('TP') and net in nets_of(k) and k not in PLACED][0]
    place(r, x, y, 0); TPS[r] = (net, x, y)
    if frm is not None: tr(net, [frm, (x, y)], w)
    elif net == GND: gv((x + 1.5, y), (x, y), 0.5)
tp(GND, 114.5, 93.0); tp(GND, 158.5, 107.0); tp(GND, 187.0, 113.5)
tp(PVCC, 187.0, YMB)
tp(P24, 171.0, YP + 2.2, (171.0, YP))
tp(VREF, 124.0, YV + 2.0, (124.0, YV))
tp(DRV, 175.6, 100.6, (XSD, 100.6))
tp('/SYNC', 185.6, 106.4, (XSY, 106.4))
tp(OWL, 165.0, Y_WL + 0.6, (165.0, Y_WL - 1.2))
tp(OWR, 165.0, Y_WR + 0.6, (165.0, Y_WR - 1.2))
tp(OTL, 169.0, C6Y - 6.3, (169.0, C6Y - 4.7))
tp(OTR, 173.5, 131.0, (172.05, 132.45))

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
for r in ('U1', 'U2', 'U3', 'U4', 'U5', 'U6', 'U10', 'U11'):
    q = FP[r].GetPosition(); ref(r, mm(q.x) - (4.7 if r in ('U1', 'U6') else 2.5), mm(q.y) - (0 if r in ('U1', 'U6') else 3.5))
ref('U6', 152.6, C6Y - 2.6)
ref('U7', XI - 2.0, YC7 - 6.6, 1.0); ref('U8', XI - 2.0, YC8 - 6.6, 1.0); ref('U12', XI - 2.0, YC12 - 6.6, 1.0)
ref('RV1', 156.4, C6Y - 11.0); ref('RV2', 158.6, C6Y + 8.2)
for s_, Y, d in (('WOOFER L', Y_WL, 4.4), ('WOOFER R', Y_WR, 4.4), ('TWEETER L', Y_TL, 7.0), ('TWEETER R', Y_TR, 7.2), ('WOOFER L EQ', Y_LL, 5.4), ('WOOFER R EQ', Y_LR, 5.4)): text(s_, X - 8.2, Y - d)
text('IN', 104.5, CY - 11.0, 1.2, 0.18); text('L', 114.4, CY - 4.6); text('R', 113.5, CY + 4.0)
text('ATT', 110.0, SY + 9.3, 1.2, 0.18)
text('0 / -6 / -12 dB', 110.0, SY + 11.2, 0.9, 0.13); text('(lever up = 0 dB)', 110.0, SY + 12.8, 0.8, 0.12)
for J, s_ in (('WOOFER_L', 'WOOFER L'), ('TWEETER_L', 'TWEETER L'), ('TWEETER_R', 'TWEETER R'), ('WOOFER_R', 'WOOFER R')):
    j_ = [x for x in FP if COMP[x]['value'] == 'SPK_' + J][0]
    q = pp(j_, '2'); text(s_, XJ - 1.5, q[1] - 4.2, 0.9, 0.14)
text('DC 24V     SPK 4 - 8 OHM,  + = UPPER PIN', XE + 196.0, Y0 + 2.6, 0.9, 0.13)
text('F1 8A', XE + 210.4, YJ + 4.2, 0.8, 0.12)
text('PWR', 162.4, YP - 8.6, 0.8, 0.12)
for y in (YC7, YC8, YC12): text('FAULT', XI - 5.6, y + YSD - 1.9, 0.8, 0.12)
TPN = {GND: 'GND', PVCC: 'PVCC', P24: '+24V', VREF: 'VREF', DRV: 'SDZ', '/SYNC': 'SYNC', OWL: 'WL', OWR: 'WR', OTL: 'TL', OTR: 'TR'}
for r, (net, x, y) in TPS.items(): text(TPN[net], x, y - 1.7, 0.8, 0.12)
text('LR4 CROSSOVER 2.89 kHz + WOOFER EQ + AMP   rev 5', 132.0, Y1 - 3.0, 1.2, 0.18)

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
for r in ('U7', 'U8', 'U12', 'C27', 'C28', 'C130', 'C40', 'C59', 'C74', 'C133'):      # no thermal reliefs on the heat and supply paths
    for p in FP[r].Pads(): p.SetLocalZoneConnection(pcbnew.ZONE_CONNECTION_FULL)
if '--nozone' not in sys.argv:
    zs = [zone(F), zone(Bk)]
    pcbnew.ZONE_FILLER(B).Fill(B.Zones())
pro = OUT[:-len('kicad_pcb')] + 'kicad_pro'
keep = open(pro, 'rb').read() if os.path.exists(pro) else None
pcbnew.SaveBoard(OUT, B)
if keep is not None: open(pro, 'wb').write(keep)   # SaveBoard rewrites the project file; put it back
print('tracks', len(TR), 'vias', len(VIAS))
