"""Places and routes the LR4 crossover board (see doc/layout.md).
usage: python route_board.py <placed-but-unrouted board> <output board>   (KiCad 10 bundled python)
The input must be the unrouted board (git show 5c3de6f:lr4-crossover.kicad_pcb or later, before routing)."""
import pcbnew, sys, math, os
BASE, OUT = sys.argv[1], sys.argv[2]
B = pcbnew.LoadBoard(BASE)
MM = pcbnew.FromMM; mm = pcbnew.ToMM
F, Bk = pcbnew.F_Cu, pcbnew.B_Cu
def V(p): return pcbnew.VECTOR2I(MM(p[0]), MM(p[1]))
FP = {f.GetReference(): f for f in B.GetFootprints()}
ROT = {'L':0,'R':180,'D':90,'U':270}
OPP = {'L':'R','R':'L','U':'D','D':'U'}
def place(ref, x, y, rot):
    f = FP[ref]; f.SetPosition(V((x,y))); f.SetOrientationDegrees(rot)
def padnet(ref, net):
    ps = [p for p in FP[ref].Pads() if p.GetNetname()==net]
    assert ps, (ref, net, [p.GetNetname() for p in FP[ref].Pads()])
    return ps
def put(ref, x, y, d, net):
    """2-pin part: the pad on `net` faces direction d"""
    f = FP[ref]
    p = padnet(ref, net)[0]
    dd = d if p.GetNumber()=='1' else OPP[d]
    place(ref, x, y, ROT[dd])
def pp(ref, key):
    """pad position by number ('1') or by net name"""
    f = FP[ref]
    for p in f.Pads():
        if p.GetNumber()==key or p.GetNetname()==key:
            q = p.GetPosition(); return (mm(q.x), mm(q.y))
    raise KeyError((ref,key))
def other(ref, net):
    n = [p.GetNetname() for p in FP[ref].Pads() if p.GetNetname()!=net]
    assert len(n)==1, (ref, net, n); return n[0]
TR = []
def tr(net, pts, w=0.25, layer=F):
    ni = B.FindNet(net); assert ni, net
    for a,b in zip(pts[:-1], pts[1:]):
        if abs(a[0]-b[0])<1e-6 and abs(a[1]-b[1])<1e-6: continue
        t = pcbnew.PCB_TRACK(B); t.SetStart(V(a)); t.SetEnd(V(b)); t.SetWidth(MM(w)); t.SetLayer(layer); t.SetNet(ni); B.Add(t)
        TR.append((net,layer,a,b,w))
VIAS = []
def via(net, p, d=0.6, drill=0.3):
    v = pcbnew.PCB_VIA(B); v.SetPosition(V(p)); v.SetDrill(MM(drill))
    try: v.SetWidth(F, MM(d))
    except TypeError: v.SetWidth(MM(d))
    v.SetLayerPair(F, Bk); v.SetNet(B.FindNet(net)); B.Add(v); VIAS.append((net,p,d))
def gv(p, frm=None, w=0.3):
    via('GND', p)
    if frm is not None: tr('GND', [frm, p], w)

P24, VREF, GND = '+24V', 'VREF', 'GND'
X = 142.0
YW_L, YW_R, YT_L, YT_R = 84.0, 98.0, 112.0, 126.0
XT = X + 10.4   # +24V trunk x (passes under the 100R output resistors)

def common(U, Y, cdec):
    c = lambda x,y: (X+x, Y+y)
    place(U, X, Y, 0)
    OA, PA, PB, OB = [f"Net-({U}{s})" for s in ('A--','A-+','B-+','B--')]
    # output/-in ties
    tr(OA, [c(-1.9,-1.905), c(-1.9,-0.635)], 0.3)
    tr(OB, [c(1.9,-0.635), c(1.9,0.635)], 0.3)
    # pin 4 ground
    tr(GND, [pp(U,'4'), c(-2.9,1.905), c(-2.9,3.4)], 0.4); via(GND, c(-2.9,3.4))
    # decoupling
    put(cdec, X+1.7, Y-3.55, 'R', P24)
    tr(P24, [pp(U,'8'), pp(cdec,P24)], 0.4)
    gv(c(-0.4,-3.55), pp(cdec,GND), 0.4)
    return c, OA, PA, PB, OB

def lp_row(U, Y, IN, A, Bs, cdec, rout):
    c, OA, PA, PB, OB = common(U, Y, cdec)
    Ra,Rb,C1,C2,Cg = A
    MA = other(Ra, IN)
    put(Rb, X-5.3, Y+0.635, 'R', PA); put(Ra, X-8.4, Y+0.635, 'L', IN)
    put(C1, X-6.125, Y-1.7, 'U', OA); put(C2, X-7.725, Y-1.7, 'U', OA)
    put(Cg, X-4.55, Y+2.95, 'U', PA)
    tr(PA, [pp(U,'3'), pp(Rb,PA), pp(Cg,PA)])
    tr(MA, [pp(Ra,MA), pp(Rb,MA), pp(C1,MA), pp(C2,MA)])
    tr(OA, [pp(U,'1'), c(-4.6,-1.905), c(-5.17,-2.475), pp(C1,OA), pp(C2,OA)])
    tr(GND, [pp(Cg,GND), c(-3.225,3.725), c(-2.9,3.4)], 0.3)
    Ra2,Rb2,C3,C4,Cg2 = Bs
    MB = other(Ra2, OA)
    put(Rb2, X+5.3, Y+1.905, 'L', PB)
    put(C3, X+6.125, Y-0.43, 'U', OB); put(C4, X+7.725, Y-0.43, 'U', OB)
    put(Cg2, X+4.55, Y+4.22, 'U', PB); put(Ra2, X+6.15, Y+4.22, 'D', OA)
    tr(PB, [pp(U,'5'), pp(Rb2,PB), pp(Cg2,PB)])
    tr(MB, [pp(Ra2,MB), pp(Rb2,MB), pp(C3,MB), pp(C4,MB)])
    put(rout, XT, Y-1.205, 'L', OB)
    tr(OB, [pp(U,'7'), c(4.2,-0.635), c(4.77,-1.205), pp(C3,OB), pp(C4,OB), pp(rout,OB)])
    tr(OA, [pp(U,'2'), c(-1.3,-0.635), c(-0.7,-0.035), c(-0.7,5.5), c(-0.1,6.1), c(5.55,6.1), c(6.15,5.5), pp(Ra2,OA)])
    gv(c(3.3,4.995), pp(Cg2,GND))
    return c

def hp_row(U, Y, IN, A, Bs, cdec):
    c, OA, PA, PB, OB = common(U, Y, cdec)
    Ca,Cb,Rf,Rg1,Rg2 = A
    MA = other(Ca, IN); mid = other(Rg2, VREF)
    put(Cb, X-5.3, Y+0.635, 'R', PA); put(Ca, X-8.4, Y+0.635, 'L', IN)
    put(Rf, X-6.1, Y-1.7, 'U', OA)
    put(Rg1, X-4.55, Y+2.95, 'U', PA); put(Rg2, X-6.9, Y+3.775, 'L', VREF)
    tr(PA, [pp(U,'3'), pp(Cb,PA), pp(Rg1,PA)])
    tr(MA, [pp(Ca,MA), pp(Cb,MA), pp(Rf,MA)])
    tr(OA, [pp(U,'1'), c(-4.6,-1.905), c(-5.2,-2.525), pp(Rf,OA)])
    tr(mid, [pp(Rg1,mid), pp(Rg2,mid)])
    Ca2,Cb2,Rf2,Rg3,Rg4 = Bs
    MB = other(Ca2, OA); mid2 = other(Rg4, VREF)
    put(Cb2, X+5.3, Y+1.905, 'L', PB); put(Rf2, X+6.1, Y-0.43, 'U', OB)
    put(Rg3, X+4.55, Y+4.22, 'U', PB); put(Ca2, X+6.15, Y+4.22, 'D', OA)
    put(Rg4, X+2.2, Y+5.3, 'L', VREF)
    tr(PB, [pp(U,'5'), pp(Cb2,PB), pp(Rg3,PB)])
    tr(MB, [pp(Rf2,MB), pp(Cb2,MB), pp(Ca2,MB)])
    tr(OB, [pp(U,'7'), c(4.2,-0.635), c(4.82,-1.255), pp(Rf2,OB)])
    tr(mid2, [pp(Rg3,mid2), c(4.3,5.3), pp(Rg4,mid2)])
    tr(OA, [pp(U,'2'), c(-1.3,-0.635), c(-0.7,-0.035), c(-0.7,3.6), c(-0.08,4.22), c(5.2,4.22), c(5.75,4.77), pp(Ca2,OA)])
    return c, pp(Rg2,VREF), pp(Rg4,VREF), pp(Rf2,OB)

BL, BR = 'Net-(U1A--)', 'Net-(U1B--)'
lp_row('U2', YW_L, BL, ('R3','R4','C2','C3','C4'), ('R5','R6','C5','C6','C7'), 'C30', 'R7')
lp_row('U4', YW_R, BR, ('R20','R21','C15','C16','C17'), ('R22','R23','C18','C19','C20'), 'C32', 'R24')
_, v3a, v3b, o3 = hp_row('U3', YT_L, BL, ('C9','C10','R9','R10','R11'), ('C11','C12','R12','R13','R14'), 'C31')
_, v5a, v5b, o5 = hp_row('U5', YT_R, BR, ('C22','C23','R26','R27','R28'), ('C24','C25','R29','R30','R31'), 'C33')
T1, T2, T3, T4 = pp('R3',BL), pp('R20',BR), pp('C9',BL), pp('C22',BR)

# ---------------- input buffer U1 ----------------
CX, CY = 123.5, 105.0
place('U1', CX, CY, -90)
PA1, PB1 = 'Net-(U1A-+)', 'Net-(U1B-+)'
put('C1', CX-1.585, 97.9, 'R', PA1); put('R2', CX-1.46, 100.0, 'R', PA1)
put('R1', CX-4.3, 97.1, 'D', '/IN_L')
put('C14', CX-2.855, 110.0, 'R', PB1); put('R19', CX-2.73, 112.1, 'R', PB1)
put('R18', CX-5.4, 110.8, 'U', '/IN_R')
put('C29', CX+1.905, 110.3, 'U', P24)
tr(PA1, [pp('U1','3'), pp('R2',PA1), pp('C1',PA1)])
tr(PB1, [pp('U1','5'), pp('C14',PB1), pp('R19',PB1)])
tr('/IN_L', [pp('J1','1'), (113.4,101.0), (116.5,97.9), pp('R1','/IN_L'), pp('C1','/IN_L')], 0.3)
tr('/IN_R', [pp('J1','3'), (116.1,109.975), pp('R18','/IN_R'), pp('C14','/IN_R')], 0.3)
gv((CX-4.3,95.2), pp('R1',GND)); gv((CX-5.4,112.75), pp('R18',GND))
tr(GND, [pp('U1','4'), (CX-1.905,103.6), (CX-1.9,104.6)], 0.4); via(GND, (CX-1.9,104.6))
tr(P24, [pp('U1','8'), pp('C29',P24)], 0.4)
gv((CX+1.905,112.2), pp('C29',GND), 0.4)
# buffered L
p1 = pp('U1','1'); p2 = pp('U1','2'); p6 = pp('U1','6'); p7 = pp('U1','7')
tr(BL, [(p2[0],101.75), (p1[0],101.75)], 0.3)
tr(BL, [p1, (p1[0],100.9), (128.2, 100.9-(128.2-p1[0])), (128.2, T1[1]+1.5), (129.7, T1[1]), T1], 0.3)
VA, VB = (127.2,102.6), (128.6,109.6)
tr(BL, [p1, VA], 0.3); via(BL, VA); via(BL, VB)
tr(BL, [VA, (127.2,108.2), VB], 0.3, Bk)
tr(BL, [VB, (128.6,110.4), (130.835,T3[1]), T3], 0.3)
# buffered R
tr(BR, [(p6[0],106.75), (p7[0],106.75)], 0.3)
tr(BR, [(p7[0],106.75), (p7[0],106.3), (p7[0]+0.7,105.6), (127.0,105.6), (131.0,101.6), (131.0,T2[1]+0.965), (131.965,T2[1]), T2], 0.3)
tr(BR, [p7, (p7[0],108.2), (CX,108.85), (CX,113.0), (129.0,118.5), (129.0,T4[1]-1.835), (130.835,T4[1]), T4], 0.3)

# ---------------- woofer outputs ----------------
def outjack(cu, cl, rdu, rdl, J, yu, nu, nl, mu, ml):
    """cu: upper cap (L), cl: lower cap (R). L trace dives under cl to reach the lower jack pin."""
    put(cu, 178.5, yu, 'R', nu); put(cl, 178.5, yu+8.9, 'R', nl)
    put(rdl, 180.6, yu+4.45, 'R', nl); put(rdu, 182.0, yu+13.725, 'U', nu)
    jl = pp(J,'1'); jr = pp(J,'3')
    tr(nu, [(179.6,yu+0.4), (178.5,yu+1.5), (178.5,yu+11.6), (179.8,yu+12.9), pp(rdu,nu), jl], 0.3)
    tr(nu, [pp(cu,nu), (179.6,yu+0.4)], 0.3)
    tr(nl, [pp(cl,nl), (182.5,yu+8.9), (186.5,yu+4.9), jr], 0.3)
    tr(nl, [pp(rdl,nl), (pp(rdl,nl)[0], yu+8.9)], 0.3)
    gv((pp(rdl,GND)[0], yu+3.25), pp(rdl,GND)); gv((182.0,yu+15.7), pp(rdu,GND))
outjack('C8','C21','R8','R25','J2', 77.6, '/OUT_WL','/OUT_WR', None, None)
outjack('C13','C26','R17','R34','J3', 114.6, '/OUT_TL','/OUT_TR', None, None)
n = 'Net-(C8-Pad1)';  a = pp('R7',n);  tr(n, [a, (169.1,a[1]), (169.1+a[1]-77.6,77.6), pp('C8',n)], 0.3)
n = 'Net-(C21-Pad1)'; a = pp('R24',n); tr(n, [a, (163.0,a[1]), (163.0+a[1]-86.5,86.5), pp('C21',n)], 0.3)

# ---------------- tweeter level + buffer U6 ----------------
C6X, C6Y = 157.0, 119.0
place('U6', C6X, C6Y, -90)
WA, WB, OA6, OB6 = 'Net-(U6A-+)', 'Net-(U6B-+)', 'Net-(U6A--)', 'Net-(U6B--)'
place('RV1', C6X-0.635, 112.7, -90); place('RV2', C6X-1.905, 125.3, 90)
put('R15', C6X-4.1, 114.15, 'R', WA)
put('R32', C6X-4.7, 125.225, 'U', WB)
OB3, OB5 = 'Net-(U3B--)', 'Net-(U5B--)'
r1 = pp('RV1','1'); tr(OB3, [o3, (o3[0],109.9), (o3[0]+0.5,109.4), (r1[0],109.4), r1])
tr(WA, [pp('RV1','2'), pp('U6','3')], 0.3); tr(WA, [pp('RV1','2'), pp('R15',WA)])
r1 = pp('RV2','1'); tr(OB5, [o5, (o5[0]+0.48,125.225), (153.2,125.225), (r1[0],r1[1]-0.98), r1])
tr(WB, [pp('RV2','2'), pp('U6','5')], 0.3)
a = pp('R32',WB); tr(WB, [pp('RV2','2'), (a[0]+0.55,123.85), a])
u = lambda n: pp('U6',n)
tr(OA6, [(u('1')[0],117.2), (u('2')[0],117.2)], 0.3)
tr(OB6, [(u('6')[0],120.8), (u('7')[0],120.8)], 0.3)
put('R16', 161.6, 114.6, 'L', OA6); put('R33', 161.6, 123.5, 'L', OB6)
tr(OA6, [u('1'), (u('1')[0],114.9), (u('1')[0]+0.3,114.6), pp('R16',OA6)])
tr(OB6, [u('7'), (u('7')[0],122.9), (u('7')[0]+0.6,123.5), pp('R33',OB6)])
n='Net-(C13-Pad1)'; tr(n, [pp('R16',n), pp('C13',n)], 0.3)
n='Net-(C26-Pad1)'; tr(n, [pp('R33',n), pp('C26',n)], 0.3)
put('C34', 161.25, 121.475, 'L', P24)
tr(P24, [u('8'), pp('C34',P24)], 0.4)
gv((162.025,120.4), pp('C34',GND))
tr(GND, [u('4'), (C6X-2.75,116.525)], 0.4); via(GND, (C6X-2.75,116.525))

# ---------------- power ----------------
place('D1', 180.5, 105.0, 0)          # K (pad1) left
place('C27', 170.5, 105.0, 180)       # + (pad1) right
tr('Net-(D1-A)', [pp('J4','1'), pp('D1','2')], 1.0)
tr(P24, [pp('D1','1'), pp('C27','1')], 1.0)
for q in ((165.6,104.4),(165.6,105.6)): via(GND, q)
tr(GND, [pp('C27','2'), (165.6,105.0)], 1.2)
tr(GND, [(165.6,104.4),(165.6,105.6)], 0.6)
put('R35', 178.0, 108.75, 'L', P24); put('D2', 181.6, 108.75, 'R', GND)
tr('Net-(D2-A)', [pp('R35','Net-(D2-A)'), pp('D2','Net-(D2-A)')])
gv((183.7,108.75), pp('D2',GND))
c27 = pp('C27','1')
tr(P24, [pp('R35',P24), (c27[0],108.75)], 0.4)
YG = 106.4   # +24V along the centre gap
tr(P24, [c27, (c27[0],108.75), (160.35,108.75), (158.0,YG), (128.4,YG), (126.9,107.9), (126.9,108.9), (126.275,109.525), pp('C29',P24)], 0.6)
# trunk up through the woofer rows (necks under R24 and R7)
def neck(net, x, y0, y1, yn, w):
    """vertical run x from y0 to y1 with 0.25 necks around each y in yn"""
    pts = sorted(yn); y = y0; s = 1 if y1>y0 else -1
    for q in (pts if s>0 else pts[::-1]):
        tr(net, [(x,y), (x,q-s*0.9)], w); tr(net, [(x,q-s*0.9), (x,q+s*0.9)], 0.25); y = q+s*0.9
    tr(net, [(x,y), (x,y1)], w)
neck(P24, XT, YG, YW_L-3.55, [YW_R-1.205, YW_L-1.205], 0.5)
tr(P24, [(XT,YW_L-3.55), pp('C30',P24)], 0.4)
tr(P24, [(XT,YW_R-3.55), pp('C32',P24)], 0.4)
a = pp('C31',P24); tr(P24, [(a[0]+2.05,YG), a], 0.4)
# into the U6 pocket under R16, through the U6 channel to U5
neck(P24, 161.6, 108.75, 118.5, [114.6], 0.4)
a = pp('C33',P24)
tr(P24, [(161.6,118.5), (160.5,119.6), (154.3,119.6), (153.7,120.2), (153.7,121.6), (152.85,a[1]), a], 0.4)
tr(P24, [(160.5,119.6), (160.5,120.6), pp('C34',P24)], 0.4)

# ---------------- VREF ----------------
place('C28', 169.6, 119.05, 0)        # + (pad1) left
put('R36', 163.6, 117.5, 'U', P24); put('R37', 163.6, 120.6, 'U', VREF)
tr(P24, [(161.6,116.3), (163.225,116.3), pp('R36',P24)], 0.3)
tr(GND, [pp('R37',GND), pp('C34',GND)], 0.3)
vj = (163.6,119.05)
tr(VREF, [pp('R36',VREF), pp('R37',VREF)], 0.4); tr(VREF, [vj, pp('C28','1')], 0.5)
for q in ((174.9,118.3),(174.9,119.8)): via(GND, q)
tr(GND, [pp('C28','2'), (174.9,119.05)], 1.0); tr(GND, [(174.9,118.3),(174.9,119.8)], 0.6)
# branch 1: hop under the +24V drop, through the U6 channel into the L-tweeter gap
V1, V2 = (160.55,118.0), (162.55,118.2)
via(VREF, V1); via(VREF, V2)
tr(VREF, [pp('R36',VREF), V2], 0.3); tr(VREF, [V2, V1], 0.3, Bk)
xv = pp('R15',VREF)[0]
tr(VREF, [V1, (160.15,118.4), (xv,118.4)], 0.3)
r3 = pp('RV1','3')
tr(VREF, [(v3a[0],v3a[1]), (v3a[0],120.0), (xv,120.0), (xv,r3[1]+0.7), (xv+0.7,r3[1]), r3], 0.3)
tr(VREF, [v3b, (v3b[0],120.0)], 0.3)
# branch 2: under R33 to the bottom margin
YV = 133.6
tr(VREF, [(164.7,119.05), (164.7,122.4), (164.6,122.5), (161.6,122.5), (161.6,128.7), (pp('R32',VREF)[0],128.7), pp('R32',VREF)], 0.3)
r3 = pp('RV2','3'); tr(VREF, [r3, (r3[0],128.7)], 0.3)
xr = pp('R32',VREF)[0]; a = pp('R19',VREF)
tr(VREF, [(xr,128.7), (xr,YV-0.6), (xr-0.6,YV), (a[0]+0.6,YV), (a[0],YV-0.6), a], 0.3)
tr(VREF, [v5a, (v5a[0],YV)], 0.3); tr(VREF, [v5b, (v5b[0],YV)], 0.3)
xc = pp('C14','1')[0]/2 + pp('C14','2')[0]/2; b = pp('R2',VREF)
tr(VREF, [a, (xc,a[1]-0.7), (xc,b[1]+0.57), b])


# ---------------- guard / stitching vias ----------------
for Y in (YW_L, YW_R, YT_L, YT_R): via(GND, (X+4.6, Y-2.55))
for q in ((150.3,113.0), (159.8,111.5), (159.3,126.3), (150.5,127.4)): via(GND, q)
def seg_d(p, a, b):
    ax,ay=a; bx,by=b; px,py=p; dx,dy=bx-ax,by-ay; L=dx*dx+dy*dy
    t = 0 if L==0 else max(0,min(1,((px-ax)*dx+(py-ay)*dy)/L))
    return math.hypot(px-ax-t*dx, py-ay-t*dy)
CY = []
for f in B.GetFootprints():
    bb = f.GetCourtyard(pcbnew.F_CrtYd).BBox()
    CY.append((mm(bb.GetLeft())-0.5, mm(bb.GetTop())-0.5, mm(bb.GetRight())+0.5, mm(bb.GetBottom())+0.5))
nst = 0
for i in range(26):
    for j in range(18):
        p = (102.0+i*4.0, 72.0+j*4.0)
        if not (101.5 < p[0] < 198.5 and 71.5 < p[1] < 138.5): continue
        if any(l<p[0]<r and t<p[1]<b for l,t,r,b in CY): continue
        if any(seg_d(p,a,b_) < w/2+0.75 for n,ly,a,b_,w in TR): continue
        if any(math.hypot(p[0]-q[0],p[1]-q[1]) < 1.2 for n,q,d in VIAS): continue
        via(GND, p); nst += 1
print('stitch', nst)

# ---------------- silkscreen ----------------
SILK = pcbnew.F_SilkS
def ref(r, x, y, h=0.8, ang=0):
    t = FP[r].Reference(); t.SetVisible(True); t.SetPosition(V((x,y))); t.SetTextAngleDegrees(ang)
    t.SetTextSize(pcbnew.VECTOR2I(MM(h),MM(h))); t.SetTextThickness(MM(0.13))
    t.SetHorizJustify(pcbnew.GR_TEXT_H_ALIGN_CENTER); t.SetVertJustify(pcbnew.GR_TEXT_V_ALIGN_CENTER)
for r,f in FP.items():
    if (r[0] in 'RC' and not r.startswith('RV') and f.GetPadCount()==2 and 'CP_Elec' not in f.GetFPID().GetUniStringLibItemName()) or r=='D2':
        f.Reference().SetVisible(False)
for U,Y in (('U2',YW_L),('U4',YW_R),('U3',YT_L),('U5',YT_R)): ref(U, X-2.5, Y-3.5)
ref('U1', 118.8, 105.0); ref('U6', 152.6, 116.4)
ref('RV1', 156.4, 108.0); ref('RV2', 155.1, 130.0)
ref('C8', 178.5, 74.0); ref('C21', 172.6, 84.8); ref('C13', 178.5, 111.0); ref('C26', 175.6, 127.4)
ref('C27', 170.5, 100.7); ref('C28', 169.6, 124.9); ref('D1', 180.5, 102.6)
def text(s, x, y, h=1.0, th=0.15):
    t = pcbnew.PCB_TEXT(B); t.SetText(s); t.SetLayer(SILK); t.SetPosition(V((x,y)))
    t.SetTextSize(pcbnew.VECTOR2I(MM(h),MM(h))); t.SetTextThickness(MM(th)); B.Add(t)
for d in list(B.GetDrawings()):
    if d.GetClass()=='PCB_TEXT':
        if d.GetText()=='L': d.SetPosition(V((117.4,100.3)))
        if d.GetText()=='R': d.SetPosition(V((117.2,108.2)))
for s,Y in (('WOOFER L',YW_L),('WOOFER R',YW_R),('TWEETER L',YT_L),('TWEETER R',YT_R)): text(s, X-8.2, Y-4.1)
ref('J2', 183.3, 75.5, 1.0); ref('J3', 183.1, 134.5, 1.0)
text('PWR', 181.6, 110.5, 0.8, 0.13)

# ---------------- zones ----------------
def zone(layer):
    z = pcbnew.ZONE(B); z.SetLayer(layer); z.SetNet(B.FindNet(GND)); z.SetZoneName('GND')
    o = z.Outline(); o.NewOutline()
    for p in ((100,70),(200,70),(200,140),(100,140)): o.Append(MM(p[0]), MM(p[1]))
    z.SetLocalClearance(MM(0.3)); z.SetMinThickness(MM(0.25))
    z.SetThermalReliefGap(MM(0.3)); z.SetThermalReliefSpokeWidth(MM(0.5))
    z.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL)
    z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
    B.Add(z); return z
if '--nozone' not in sys.argv:
    zs = [zone(F), zone(Bk)]
    pcbnew.ZONE_FILLER(B).Fill(B.Zones())
pro = OUT[:-len('kicad_pcb')] + 'kicad_pro'
keep = open(pro,'rb').read() if os.path.exists(pro) else None
pcbnew.SaveBoard(OUT, B)
if keep is not None: open(pro,'wb').write(keep)   # SaveBoard rewrites the project file; put it back
print('tracks', len(TR), 'vias', len(VIAS))
