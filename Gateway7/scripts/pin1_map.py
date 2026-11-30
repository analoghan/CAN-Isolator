# Pin-1 map of the assembled (bottom) side as an SVG, to compare with JLC's placement preview.
import os, pcbnew
G = os.path.dirname(os.path.abspath(__file__)) + '/../'
b = pcbnew.LoadBoard(G + 'DTM4CanGateway7.kicad_pcb'); T = pcbnew.ToMM
X0, X1, Y0, Y1 = 12.0, 137.0, 0.5, 33.71; S = 12; M = 20
X = lambda x: M + (X1 - x) * S                     # mirrored: seen from the bottom
Y = lambda y: M + 22 + (y - Y0) * S
o = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 %d %d" font-family="Helvetica,Arial,sans-serif">' % (2 * M + (X1 - X0) * S, 2 * M + 22 + (Y1 - Y0) * S),
     '<rect width="100%" height="100%" fill="#fff"/>',
     '<text x="%d" y="24" font-size="18" font-weight="bold">Gateway7 rC1, bottom side as assembled. Red = pin 1 (diodes: cathode; D3 has no polarity).</text>' % M,
     '<rect x="%g" y="%g" width="%g" height="%g" fill="#f3f6f3" stroke="#333"/>' % (X(X1), Y(Y0), (X1 - X0) * S, (Y1 - Y0) * S)]
labels = []
for f in b.GetFootprints():
    ref = f.GetReference()
    polar = ref[0] in 'UDKJ' or ref.startswith('LED')
    for p in f.Pads():
        bb = p.GetBoundingBox(); n = p.GetNumber()
        red = polar and n in ('1', 'A1', 'A1B12') and f.IsFlipped() and ref != 'D3'
        o.append('<rect x="%g" y="%g" width="%g" height="%g" fill="%s"/>' % (X(T(bb.GetRight())), Y(T(bb.GetY())), T(bb.GetWidth()) * S, T(bb.GetHeight()) * S, '#e00000' if red else '#b9bfc6'))
    if f.IsFlipped():
        c = f.GetCourtyard(pcbnew.B_CrtYd).BBox()
        o.append('<rect x="%g" y="%g" width="%g" height="%g" fill="none" stroke="#555" stroke-width="0.8"/>' % (X(T(c.GetRight())), Y(T(c.GetY())), T(c.GetWidth()) * S, T(c.GetHeight()) * S))
        labels.append('<text x="%g" y="%g" font-size="%d" text-anchor="middle" fill="#0033aa" font-weight="bold">%s</text>' % (X(T(c.Centre().x)), Y(T(c.Centre().y)) + 4, 12 if polar else 8, ref))
open(G + 'fab/DTM4CanGateway7_rC1_pin1_map.svg', 'w').write('\n'.join(o + labels + ['</svg>']))
print('pin-1 map written')
