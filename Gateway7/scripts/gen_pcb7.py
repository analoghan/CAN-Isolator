# Build DTM4CanGateway7.kicad_pcb (rev C1): 6 vertical DTM04 ports + integrated ESP32-C6 dual CAN.
# All SMD parts on the BOTTOM side (top stays flat against the housing). 2 layers, 2 oz.
# Run:  /Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/Current/bin/python3 gen_pcb7.py [place]
import sys
sys.path.insert(0, __import__('os').path.dirname(__file__))
from pcb7_lib import *

ONLY_PLACE = 'place' in sys.argv
bd = Board(); b = bd.b; bd.setup_rules()
trk, via = bd.trk, bd.via

X0, Y0, X1, Y1 = 12.0, 0.5, 137.0, 33.71           # board outline (rev B was y 12.6..33.71)
pin = bd.dtm_ports()                               # J1..J6 pads (DTM cavities): 1 +12V, 2 GND, 3 CAN H, 4 CAN L

# ------------------------------------------------------------------ placement (bottom side)
P = {}
def pl(ref, x, y, rot=0, **kw): P[ref] = bd.place(ref, x, y, rot, **kw); return P[ref]

# ESP32-C6-MINI-1U, rotated so the USB/LED/BOOT/RS pin row faces the board interior
pl('U2', 96.0, 8.2, 180)
pl('C6', 104.8, 5.0, 90);  pl('C7', 104.8, 2.0, 0)         # 3V3 decoupling at pin 3 (101.9, 5.8)
pl('R5', 104.8, 8.9, 0);   pl('C8', 104.8, 10.5, 0)        # EN RC at pin 8 (101.9, 9.8)
pl('SW1', 110.0, 4.0, 0)                                    # RESET
pl('SW2', 110.0, 11.4, 0)                                   # BOOT
pl('R8', 90.4, 16.4, 90); pl('R7', 91.8, 16.4, 90); pl('R6', 93.2, 16.4, 90)   # LED series R, GPIO8 / GPIO9 pull-ups
pl('LED1', 117.6, 11.8, 0); pl('C9', 117.6, 15.0, 0)          # LED clear of the +12V trunk (reverse-mount cutout)

# CAN transceivers, CAN side facing left
pl('U3', 84.0, 4.8, 180);  pl('C10', 88.4, 4.8, 90)
pl('U4', 84.0, 11.6, 180); pl('C11', 88.4, 11.6, 90)

# buck (moved left): +12V tap -> F1 -> D1 -> VIN_L (D3 TVS, C13) -> FB1 -> VIN_B (C1, C2) -> U1 -> SW (D4 catch, L1) -> +3V3 (C4, C5)
pl('F1', 36.0, 15.5, 0)
pl('D1', 40.0, 15.5, 180)
pl('D3', 36.6, 10.4, 90)                                   # TVS right at the F1 / D1 node
pl('C13', 41.5, 5.5, 180)
pl('FB1', 45.6, 5.5, 0)
pl('C1', 50.0, 5.5, 180)
pl('C2', 50.0, 2.6, 180)
pl('U1', 55.0, 5.0, 180)
pl('C3', 55.0, 2.4, 180)
pl('L1', 60.5, 5.0, 0)
pl('D4', 60.6, 12.0, 0)
pl('R3', 57.0, 9.0, 90); pl('R4', 55.6, 9.0, 90)
pl('C4', 64.6, 4.0, 90);  pl('C5', 64.6, 8.0, 90)
# CAN bus TVS arrays beside each transceiver
pl('D5', 76.4, 4.6, 0)
pl('D6', 74.4, 11.6, 90)

# USB-C at the right end (mouth on the board edge), ESD, CC, VBUS OR diode
pl('J7', 133.3, 8.0, 270)
pl('U5', 124.0, 8.0, 0)
pl('R9', 124.0, 4.4, 0); pl('R10', 124.0, 11.6, 0)
pl('C12', 124.0, 2.6, 0)
pl('D2', 124.0, 14.4, 0)

# software-switched termination (110R + CPC1017N photorelay, LED via 470R from GPIO20/21)
pl('R1', 16.0, 12.0, 0); pl('K1', 23.0, 12.0, 180); pl('R11', 28.4, 10.7, 90)      # bus A, by port 1 on the CAN0 pair
pl('R2', 70.0, 9.6, 0);  pl('K2', 68.5, 14.0, 0); pl('R12', 64.0, 15.2, 90)   # bus B, beside U4 at the CAN1 risers

for ref in sorted(P):
    print(ref, {k: v for k, v in P[ref].items() if not k.endswith('*')})

# ------------------------------------------------------------------ outline
r = pcbnew.PCB_SHAPE(b); r.SetShape(pcbnew.SHAPE_T_RECT); r.SetStart(V(X0, Y0)); r.SetEnd(V(X1, Y1))
r.SetLayer(pcbnew.Edge_Cuts); r.SetWidth(mm(0.1)); b.Add(r)

if ONLY_PLACE:
    b.Save(G + 'DTM4CanGateway7.kicad_pcb'); print('placement saved'); sys.exit()

# ------------------------------------------------------------------ fixed pre-routes (locked; the autorouter keeps them)
def lk(fn, *a, **k):
    n0 = len(list(b.GetTracks())); fn(*a, **k)
    for t in list(b.GetTracks())[n0:]: t.SetLocked(True)
YT = 17.4                                          # +12V trunk (top), 2 mm
lk(trk, [pin[0]['1'], (pin[0]['1'][0], YT), (pin[5]['1'][0], YT), pin[5]['1']], 2.0, F, '+12V')
for k in range(1, 5): lk(trk, [(pin[k]['1'][0], YT), pin[k]['1']], 2.0, F, '+12V')
# logic tap: trunk -> via -> F1 pad 1 (bottom)
lk(via, P['F1']['1'][0], YT, '+12V', 0.8, 0.4)
lk(trk, [(P['F1']['1'][0], YT), P['F1']['1']], 0.6, B, '+12V')

# bus B as an adjacent pair BELOW the pad rows (bottom layer): H at y 29.0, L at y 29.8.
# H stubs go straight up to pin 2 (bottom row); L stubs hop to the top layer and pass left of pin 2 up to pin 1.
YH, YL = 29.0, 29.8
XH, XLr = 77.8, 78.7                               # U4 risers in the J3-J4 gap, tied straight to J4's pins
lk(trk, [(pin[1]['3'][0], YH), (pin[5]['3'][0], YH)], 0.3, B, 'CANB_H')
lk(trk, [(pin[1]['4'][0] - 2.4, YL), (pin[5]['4'][0] - 2.4, YL)], 0.3, B, 'CANB_L')
for k in range(1, 6):
    lk(trk, [(pin[k]['3'][0], YH), pin[k]['3']], 0.3, B, 'CANB_H')
    xs = pin[k]['4'][0] - 2.4
    lk(via, xs, YL, 'CANB_L')
    lk(trk, [(xs, YL), (xs, pin[k]['4'][1]), pin[k]['4']], 0.3, F, 'CANB_L')
u4 = P['U4']                                       # 7 CANH, 6 CANL on its left side
lk(trk, [u4['7'], (XH, u4['7'][1]), (XH, pin[3]['3'][1]), pin[3]['3']], 0.3, B, 'CANB_H')
lk(trk, [u4['6'], (XLr, u4['6'][1]), (XLr, pin[3]['4'][1]), pin[3]['4']], 0.3, B, 'CANB_L')

# bus A pair: U3 -> top layer along the back edge -> R1 / JP1 -> port 1 (J1)
u3 = P['U3']                                       # 7 CANH, 6 CANL
XV = 79.4; YHa, YLa = 1.5, 2.3
lk(trk, [u3['7'], (XV, u3['7'][1])], 0.3, B, 'CANA_H'); lk(via, XV, u3['7'][1], 'CANA_H')
lk(trk, [u3['6'], (XV, u3['6'][1])], 0.3, B, 'CANA_L'); lk(via, XV, u3['6'][1], 'CANA_L')
xr1 = P['R1']['1'][0]; xjp = 25.2                  # R1 pad 1 = CANA_H (bottom SMD); L drops straight to port 1
lk(trk, [(XV, u3['7'][1]), (XV, YHa), (xr1, YHa), (xr1, P['R1']['1'][1] - 1.5)], 0.3, F, 'CANA_H')
lk(via, xr1, P['R1']['1'][1] - 1.5, 'CANA_H'); lk(trk, [(xr1, P['R1']['1'][1] - 1.5), P['R1']['1']], 0.3, B, 'CANA_H')
lk(trk, [(xr1, P['R1']['1'][1] - 1.5), (xr1, pin[0]['3'][1]), pin[0]['3']], 0.3, F, 'CANA_H')
lk(trk, [(XV, u3['6'][1]), (XV - 0.8, u3['6'][1]), (XV - 0.8, YLa), (xjp, YLa), (xjp, 19.5), pin[0]['4']], 0.3, F, 'CANA_L')

# +3V3 backbone (top layer): buck output (C5) + feedback divider top (R3) -> module pin 3 / C6
def padnet(ref, net):
    return [v for k, v in P[ref].items() if not k.endswith('*') and bd.parts[ref]['nets'].get(k) == net][0]
c5 = padnet('C5', '+3V3'); r3 = padnet('R3', '+3V3'); m3 = P['U2']['3']
YB = 7.0
vA = (r3[0] + 1.2, r3[1]); vB = (c5[0] + 1.2, c5[1]); vC = (m3[0] + 1.4, YB)
lk(trk, [r3, vA], 0.5, B, '+3V3'); lk(via, *vA, '+3V3')
lk(trk, [c5, vB], 0.5, B, '+3V3'); lk(via, *vB, '+3V3')
lk(trk, [vA, (vA[0], YB), (vB[0], YB), vC], 0.5, F, '+3V3'); lk(trk, [vB, (vB[0], YB)], 0.5, F, '+3V3')
lk(via, *vC, '+3V3'); lk(trk, [vC, (m3[0] + 0.7, m3[1]), m3], 0.5, B, '+3V3')

# buck switch node (hand-routed, short and wide): U1 SW -> C3 (bootstrap), L1, D4 catch diode; CB pin -> C3
u1 = P['U1']; l1 = P['L1']; c3sw = padnet('C3', 'BUCK_SW'); c3cb = padnet('C3', 'BUCK_CB'); d4k = padnet('D4', 'BUCK_SW')
YS = 1.45
lk(trk, [u1['6'], (u1['6'][0], YS), (l1['1'][0], YS), l1['1']], 0.6, B, 'BUCK_SW')
lk(trk, [(u1['6'][0], c3sw[1]), c3sw], 0.4, B, 'BUCK_SW')
lk(trk, [c3cb, (u1['1'][0], c3cb[1] + 0.8), u1['1']], 0.25, B, 'BUCK_CB')
lk(trk, [d4k, (l1['1'][0] + 0.3, d4k[1] - 0.7), (l1['1'][0] + 0.3, l1['1'][1] + 1.6)], 0.6, B, 'BUCK_SW')

# VIN_L: USB OR diode (D2, right end) -> top-layer feed just inside the +12V trunk -> buck input node
d2k = padnet('D2', 'VIN_L'); d1k = padnet('D1', 'VIN_L'); d3f = padnet('D3', 'VIN_F'); f1o = padnet('F1', 'VIN_F'); d1a = padnet('D1', 'VIN_F'); c13 = padnet('C13', 'VIN_L'); fb1 = padnet('FB1', 'VIN_L')
YV = 15.7; xn = 43.4
lk(trk, [d2k, (d2k[0], YV)], 0.5, B, 'VIN_L'); lk(via, d2k[0], YV, 'VIN_L')
lk(trk, [(d2k[0], YV), (xn, YV)], 0.5, F, 'VIN_L'); lk(via, xn, YV, 'VIN_L')
lk(trk, [d1k, (xn, d1k[1]), (xn, YV)], 0.5, B, 'VIN_L')
lk(trk, [(xn, d1k[1]), (xn, c13[1]), c13, fb1], 0.5, B, 'VIN_L')
lk(trk, [f1o, d1a], 0.8, B, 'VIN_F'); lk(trk, [f1o, (f1o[0], d3f[1]), d3f], 0.8, B, 'VIN_F')

# USB-C: tie the two VBUS pin pairs together through the top layer
vb = sorted({v for k, v in P['J7'].items() if not k.endswith('*') and bd.parts['J7']['nets'].get(k) == 'VBUS'}, key=lambda t: t[1])
xv = vb[0][0] - 1.35
lk(trk, [vb[0], (xv, vb[0][1])], 0.5, B, 'VBUS'); lk(trk, [vb[-1], (xv, vb[-1][1])], 0.5, B, 'VBUS')
lk(via, xv, vb[0][1], 'VBUS'); lk(via, xv, vb[-1][1], 'VBUS'); lk(trk, [(xv, vb[0][1]), (xv, vb[-1][1])], 0.5, F, 'VBUS')

# ------------------------------------------------------------------ GND fanout: a via beside every bottom SMD GND pad
import math
def copper_hit(x, y, r, net_ok='GND'):
    pt = V(x, y)
    for f in b.GetFootprints():
        for pd in f.Pads():
            if pd.HitTest(pt, mm(r)) and (pd.GetNetname() != net_ok or pd.GetAttribute() != pcbnew.PAD_ATTRIB_SMD or True):
                if pd.GetNetname() != net_ok: return True
                if pd.HitTest(pt, mm(0.3)): return True        # never via-in-pad
        if f.GetReference() == 'LED1' and f.GetBoundingBox().Inflate(mm(0.6)).Contains(pt): return True
    for t in b.GetTracks():
        if t.GetNetname() != net_ok and t.HitTest(pt, mm(r)): return True
        if t.Type() == pcbnew.PCB_VIA_T and (t.GetPosition() - pt).EuclideanNorm() < mm(0.9): return True
    if not (X0 + 0.9 < x < X1 - 0.9 and Y0 + 0.9 < y < Y1 - 0.9): return True
    return False
# module pin 14 (GND) sits between signal pins on the inner row: straight-down stub to its own via
lk(trk, [P['U2']['14'], (P['U2']['14'][0], P['U2']['14'][1] + 1.6)], 0.3, B, 'GND'); lk(via, P['U2']['14'][0], P['U2']['14'][1] + 1.6, 'GND')
# module corner GND pad 51 (inner-left): its own via, below the module
lk(trk, [P['U2']['51'], (P['U2']['51'][0], P['U2']['51'][1] + 1.5)], 0.4, B, 'GND'); lk(via, P['U2']['51'][0], P['U2']['51'][1] + 1.5, 'GND')
# ESD chip GND (inner side) and LED decoupling GND: explicit vias
lk(trk, [P['U5']['2'], (P['U5']['2'][0] - 1.4, P['U5']['2'][1])], 0.4, B, 'GND'); lk(via, P['U5']['2'][0] - 1.4, P['U5']['2'][1], 'GND')
lk(trk, [P['C9']['2'], (P['C9']['2'][0] + 1.2, P['C9']['2'][1] - 0.8)], 0.4, B, 'GND'); lk(via, P['C9']['2'][0] + 1.2, P['C9']['2'][1] - 0.8, 'GND')
fan = 0
for f in b.GetFootprints():
    if not f.IsFlipped(): continue
    for pd in f.Pads():
        if pd.GetNetname() != 'GND' or pd.GetAttribute() != pcbnew.PAD_ATTRIB_SMD: continue
        px, py = pcbnew.ToMM(pd.GetPosition().x), pcbnew.ToMM(pd.GetPosition().y)
        near = [t for t in b.GetTracks() if t.Type() == pcbnew.PCB_VIA_T and t.GetNetname() == 'GND'
                and (t.GetPosition() - pd.GetPosition()).EuclideanNorm() < mm(1.6)]
        if near: continue
        best = None
        hs = max(pcbnew.ToMM(pd.GetBoundingBox().GetWidth()), pcbnew.ToMM(pd.GetBoundingBox().GetHeight())) / 2
        for rr in [hs + 0.55, hs + 0.8, hs + 1.1, hs + 1.5]:
            for a in range(0, 360, 20):
                x, y = px + rr * math.cos(math.radians(a)), py + rr * math.sin(math.radians(a))
                if copper_hit(x, y, 0.3 + 0.25): continue
                # the stub must not cross other-net copper either
                ok = all(not copper_hit(px + (x - px) * k / 6, py + (y - py) * k / 6, 0.2 + 0.2) or k <= 1 for k in range(1, 6))
                if ok: best = (x, y); break
            if best: break
        if best:
            lk(via, round(best[0], 3), round(best[1], 3), 'GND'); lk(trk, [(px, py), (round(best[0], 3), round(best[1], 3))], 0.4, B, 'GND'); fan += 1
print('GND fanout vias', fan)

# ------------------------------------------------------------------ DSN for Freerouting
b.Save(G + 'DTM4CanGateway7.kicad_pcb')
DSN = sys.argv[sys.argv.index('dsn') + 1] if 'dsn' in sys.argv else '/tmp/gw7.dsn'
b2 = pcbnew.LoadBoard(G + 'DTM4CanGateway7.kicad_pcb')   # reload so the rev C project's net classes / rules apply
print('DSN export', pcbnew.ExportSpecctraDSN(b2, DSN), DSN)
