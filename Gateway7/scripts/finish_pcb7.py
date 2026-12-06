# Import the Freerouting session, add GND pours + stitching, labels, fill, save.
# Usage: <kicad python> finish_pcb7.py <session.ses>
import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pcb7_lib import *

PCB = G + 'DTM4CanGateway7.kicad_pcb'
b = pcbnew.LoadBoard(PCB)
n_before = len([t for t in b.GetTracks()])
ok = pcbnew.ImportSpecctraSES(b, sys.argv[1])
print('SES import', ok, 'tracks before', n_before, 'after', len(list(b.GetTracks())))
N = b.FindNet
X0, Y0, X1, Y1 = 12.0, 0.5, 137.0, 33.71

def via(x, y, net='GND', d=0.6, drill=0.3):
    v = pcbnew.PCB_VIA(b); v.SetPosition(V(x, y)); v.SetDrill(mm(drill)); v.SetWidth(mm(d)); v.SetNet(N(net)); b.Add(v)

for z in list(b.Zones()): b.Remove(z)
for layer in (F, B):
    z = pcbnew.ZONE(b); z.SetLayer(layer); z.SetNet(N('GND'))
    o = z.Outline(); o.NewOutline()
    for x, y in [(X0 + .3, Y0 + .3), (X1 - .3, Y0 + .3), (X1 - .3, Y1 - .3), (X0 + .3, Y1 - .3)]: o.Append(mm(x), mm(y))
    z.SetLocalClearance(mm(0.25)); z.SetMinThickness(mm(0.25))
    z.SetPadConnection(pcbnew.ZONE_CONNECTION_FULL)
    z.SetThermalReliefGap(mm(0.3)); z.SetThermalReliefSpokeWidth(mm(0.4))
    z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
    b.Add(z)

# hand-soldered through-hole pads (DTM pins, jumpers) keep thermal reliefs
for f in b.GetFootprints():
    if f.GetReference().startswith(('J1', 'J2', 'J3', 'J4', 'J5', 'J6', 'JP')) and f.GetReference() != 'J7':
        for p in f.Pads(): p.SetLocalZoneConnection(pcbnew.ZONE_CONNECTION_THERMAL)
# no-connect pins get the schematic's 'unconnected-(...)' nets (keeps schematic parity clean)
import re, subprocess
NET = '/tmp/gw7_parity.net'
subprocess.run(['/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli', 'sch', 'export', 'netlist', '-o', NET, G + 'DTM4CanGateway7.kicad_sch'], capture_output=True)
nl = open(NET).read()
fps = {f.GetReference(): f for f in b.GetFootprints()}
for m in re.finditer(r'\(net\s*\(code "?\d+"?\)\s*\(name "(unconnected-[^"]*)"\)(.*?)(?=\(net\s*\(code|\Z)', nl, re.S):
    for ref, pnum in re.findall(r'\(ref "([^"]*)"\)\s*\(pin "([^"]*)"\)', m.group(2)):
        if ref in fps:
            ni = b.FindNet(m.group(1))
            if ni is None: ni = pcbnew.NETINFO_ITEM(b, m.group(1)); b.Add(ni)
            for p in fps[ref].Pads():
                if p.GetNumber() == pnum: p.SetNet(ni)
# stitching: a grid of candidate GND vias, kept only where nothing else is nearby
filler = pcbnew.ZONE_FILLER(b); filler.Fill(b.Zones())
items = []
for t in b.GetTracks(): items.append(t)
for f in b.GetFootprints():
    for p in f.Pads(): items.append(p)
def clear(x, y, r=0.3 + 0.25):
    pt = V(x, y)
    for it in items:
        if it.GetNetname() == 'GND' and it.Type() == pcbnew.PCB_VIA_T:
            if (it.GetPosition() - pt).EuclideanNorm() < mm(1.5): return False
            continue
        if it.HitTest(pt, mm(r)): return False
    for f in b.GetFootprints():
        if f.GetCourtyard(pcbnew.B_CrtYd).Collide(pt, mm(0.3)) or f.GetCourtyard(pcbnew.F_CrtYd).Collide(pt, mm(0.3)): return False
    zf = [z for z in b.Zones()]
    return all(z.HitTestFilledArea(z.GetLayer(), pt) for z in zf)
added = 0
yy = 1.4
while yy < Y1 - 0.8:
    xx = X0 + 1.2
    while xx < X1 - 0.8:
        if clear(xx, yy):
            via(xx, yy); added += 1
            items.append(list(b.GetTracks())[-1])
        xx += 3.0
    yy += 3.0
print('stitching vias', added)

# GND connectivity: fragments of both pours + GND vias / through-hole pads form a graph; link every
# component that is not part of the main one with a via placed where both layers have main-or-own copper.
def frags():
    out = []
    for zn in b.Zones():
        poly = zn.GetFilledPolysList(zn.GetLayer())
        for i in range(poly.OutlineCount()):
            one = pcbnew.SHAPE_POLY_SET(); one.AddOutline(poly.Outline(i))
            for h in range(poly.HoleCount(i)): one.AddHole(poly.Hole(i, h))
            out.append((zn.GetLayer(), one))
    return out
def gnd_links():
    vs = [t.GetPosition() for t in b.GetTracks() if t.Type() == pcbnew.PCB_VIA_T and t.GetNetname() == 'GND']
    vs += [p.GetPosition() for f in b.GetFootprints() for p in f.Pads() if p.GetNetname() == 'GND' and p.GetAttribute() == pcbnew.PAD_ATTRIB_PTH]
    return vs
def components(fr):
    par = list(range(len(fr)))
    def find(i):
        while par[i] != i: par[i] = par[par[i]]; i = par[i]
        return i
    for v in gnd_links():
        hit = [i for i, (_, poly) in enumerate(fr) if poly.Contains(v)]
        for h in hit[1:]: par[find(h)] = find(hit[0])
    comp = {}
    for i in range(len(fr)): comp.setdefault(find(i), []).append(i)
    return sorted(comp.values(), key=lambda c: -sum(fr[i][1].Area() for i in c))
def link_pass():
    fr = frags(); comps = components(fr)
    if len(comps) == 1: return 0
    main = comps[0]; added = 0
    for c in comps[1:]:
        done = False
        for i in c:
            layer, poly = fr[i]
            other = [fr[j][1] for j in main if fr[j][0] != layer]
            bb = poly.BBox(); yy = pcbnew.ToMM(bb.GetY()) + 0.35
            while yy < pcbnew.ToMM(bb.GetBottom()) and not done:
                xx = pcbnew.ToMM(bb.GetX()) + 0.35
                while xx < pcbnew.ToMM(bb.GetRight()) and not done:
                    pt = V(xx, yy)
                    if poly.Contains(pt) and any(o.Contains(pt) for o in other) and clear(xx, yy, 0.3 + 0.2):
                        via(xx, yy); items.append(list(b.GetTracks())[-1]); done = True; added += 1
                    xx += 0.15
                yy += 0.15
            if done: break
        if not done:
            bb = fr[c[0]][1].BBox(); print('  unlinked GND fragment near', [round(v, 2) for v in pcbnew.ToMM(bb.Centre())], pcbnew.LayerName(fr[c[0]][0]), 'area mm2', round(sum(fr[i][1].Area() for i in c) / 1e12, 2))
    return added
for k in range(6):
    filler.Fill(b.Zones())
    n = link_pass(); print('GND link vias pass', k, n)
    if not n: break

def txt(s, x, y, size=0.8, layer=pcbnew.B_SilkS):
    t = pcbnew.PCB_TEXT(b); t.SetText(s); t.SetPosition(V(x, y)); t.SetLayer(layer)
    t.SetTextSize(V(size, size)); t.SetTextThickness(mm(0.12)); t.SetMirrored(layer == pcbnew.B_SilkS); b.Add(t)
txt('DTM4 CAN GATEWAY 7 rC1 - 2oz Cu', 40.0, 32.6, 0.8)
txt('12V 2.5A MAX, FUSED UPSTREAM', 98.0, 32.6, 0.8)
fps['SW1'].Reference().SetVisible(False); fps['SW2'].Reference().SetVisible(False)
txt('RESET', 110.0, 7.45, 0.7); txt('BOOT', 110.0, 14.9, 0.7)
for k in range(6): txt('P%d' % (k + 1), 23.756 + 20.3 * k, 24.07, 1.0, pcbnew.F_SilkS)
tb = b.GetTitleBlock(); tb.SetTitle('DTM4 CAN Gateway 7'); tb.SetRevision('C1'); b.SetTitleBlock(tb)
txt('CAN0 / port 1', 22.0, 31.2, 0.8)
txt('CAN1 / ports 2-6', 64.0, 31.2, 0.8)

filler.Fill(b.Zones())
b.Save(PCB)
print('saved')
