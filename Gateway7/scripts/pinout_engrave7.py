# Draws the DTM port pinout for laser engraving on the bottom of the Gateway7 tray:
#   docs/images/engrave/gw7-pinout-engrave.svg  (real size in mm, one colour, text as outlines)
#   docs/images/engrave/gw7-pinout-preview.png  (to check it on screen)
# Pin positions come from the board: Gateway7 footprint pads, latch at the back of the housing.
# Looking into a port from outside, latch up:   4 1
#                                               3 2
# Needs: fonttools shapely pillow, and Michroma-Regular.ttf (SIL OFL; Google Fonts) given as the first argument
# or in MICHROMA. Run: python pinout_engrave7.py /path/to/Michroma-Regular.ttf
import os, sys
from fontTools.ttLib import TTFont
from fontTools.pens.basePen import BasePen
from shapely.geometry import Polygon, Point, box
from shapely.ops import unary_union
from shapely import affinity
from PIL import Image, ImageDraw

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, '..', '..', 'docs', 'images', 'engrave')
FONT = sys.argv[1] if len(sys.argv) > 1 else os.environ.get('MICHROMA', 'Michroma-Regular.ttf')

PINS = {1: (+1, +1), 2: (+1, -1), 3: (-1, -1), 4: (-1, +1)}     # (right?, latch side?) seen looking in, latch up
SIGNAL = {1: '+12V', 2: 'GND', 3: 'CAN-H', 4: 'CAN-L'}
W = 34.0                                                         # artwork width, mm (38 mm clear between the M2 screws)

# ---- text as outlines ----------------------------------------------------------------------------
class FlatPen(BasePen):
    def __init__(s, gs): super().__init__(gs); s.rings = []; s.cur = []
    def _moveTo(s, p): s.cur = [p]
    def _lineTo(s, p): s.cur.append(p)
    def _curveToOne(s, p1, p2, p3):
        p0 = s.cur[-1]
        for i in range(1, 13):
            t = i / 12; a = (1 - t)
            s.cur.append((a**3*p0[0] + 3*a*a*t*p1[0] + 3*a*t*t*p2[0] + t**3*p3[0],
                          a**3*p0[1] + 3*a*a*t*p1[1] + 3*a*t*t*p2[1] + t**3*p3[1]))
    def _qCurveToOne(s, p1, p2):
        p0 = s.cur[-1]
        for i in range(1, 9):
            t = i / 8; a = 1 - t
            s.cur.append((a*a*p0[0] + 2*a*t*p1[0] + t*t*p2[0], a*a*p0[1] + 2*a*t*p1[1] + t*t*p2[1]))
    def _closePath(s):
        if len(s.cur) > 2: s.rings.append(s.cur)
        s.cur = []
    _endPath = _closePath

font = TTFont(FONT); gs = font.getGlyphSet(); cmap = font.getBestCmap()
CAP = font['OS/2'].sCapHeight; HMTX = font['hmtx']

def text(s, cap, x, y, anchor='l', track=0.06):
    """Text with cap height `cap` mm; (x, y) = left/centre/right of the baseline, y up."""
    k = cap / CAP; shapes = []; pen_x = 0.0
    for ch in s:
        g = cmap[ord(ch)]
        if ch != ' ':
            p = FlatPen(gs); gs[g].draw(p)
            geom = None
            for r in p.rings:                     # even-odd: holes in letters
                pl = Polygon(r).buffer(0)
                geom = pl if geom is None else geom.symmetric_difference(pl)
            if geom is not None: shapes.append(affinity.translate(geom, pen_x, 0))
        pen_x += HMTX[g][0] + track * CAP
    width = (pen_x - track * CAP) * k
    g = affinity.scale(unary_union(shapes), k, k, origin=(0, 0))
    dx = {'l': 0, 'c': -width / 2, 'r': -width}[anchor]
    return affinity.translate(g, x + dx, y), width

def rrect(cx, cy, w, h, r):
    return box(cx - w / 2 + r, cy - h / 2 + r, cx + w / 2 - r, cy + h / 2 - r).buffer(r, quad_segs=16)

# ---- layout (y up, mm) ---------------------------------------------------------------------------
ink = []
H = 40.0
t, _ = text('DTM PINOUT', 2.6, W / 2, H - 2.6, 'c'); ink.append(t)
t, _ = text('LOOKING INTO PORT', 1.3, W / 2, H - 5.4, 'c'); ink.append(t)

# port: outline ring with the latch tab on top, scaled 0.8 from the printed port's opening (16.7 x 13.7)
PX, PY, PW, PH, LINE = W / 2, 21.0, 13.4, 11.0, 0.4
outer = rrect(PX, PY, PW, PH, 2.4)
ring = outer.difference(rrect(PX, PY, PW - 2 * LINE, PH - 2 * LINE, 2.4 - LINE))
latch = box(PX - 2.6, PY + PH / 2 - 0.01, PX + 2.6, PY + PH / 2 + 1.6).difference(
        box(PX - 2.6 + LINE, PY + PH / 2 - 0.5, PX + 2.6 - LINE, PY + PH / 2 + 1.6 - LINE))
ink += [ring, latch]
t, _ = text('LATCH', 1.0, PX, PY + PH / 2 + 2.3, 'c'); ink.append(t)

# pins: solid discs with the cavity number knocked out; pitch 0.8 x the real 7.11 x 4.19 mm
DX, DY, R = 0.8 * 7.112 / 2, 0.8 * 4.191 / 2, 1.45
for n, (sx, sy) in PINS.items():
    cx, cy = PX + sx * DX, PY + sy * DY
    num, _ = text(str(n), 1.5, cx, cy - 0.75, 'c')
    ink.append(Point(cx, cy).buffer(R, quad_segs=24).difference(num))
    lab, _ = text(SIGNAL[n], 1.5, PX + sx * (PW / 2 + 1.0), cy - 0.75, 'l' if sx > 0 else 'r')
    ink.append(lab)

# buses and supply
t, _ = text('1A = BUS A', 1.5, W / 2, 9.4, 'c'); ink.append(t)
t, _ = text('1B-5B = BUS B', 1.5, W / 2, 6.6, 'c'); ink.append(t)
t, _ = text('12V 2.5A MAX', 1.5, W / 2, 2.4, 'c'); ink.append(t)
ink.append(box(4.0, 4.65, W - 4.0, 4.95))                      # thin rule between buses and supply

art = unary_union(ink)
minx, miny, maxx, maxy = art.bounds
art = affinity.translate(art, -minx, -miny)
AW, AH = maxx - minx, maxy - miny

# ---- SVG (y down) --------------------------------------------------------------------------------
def ring_d(coords):
    pts = list(coords)[:-1]
    return 'M' + 'L'.join('%.4f %.4f' % (x, AH - y) for x, y in pts) + 'Z'

paths = []
for poly in getattr(art, 'geoms', [art]):
    d = ring_d(poly.exterior.coords) + ''.join(ring_d(i.coords) for i in poly.interiors)
    paths.append('  <path d="%s"/>' % d)
os.makedirs(OUT, exist_ok=True)
svg = os.path.join(OUT, 'gw7-pinout-engrave.svg')
with open(svg, 'w') as f:
    f.write('<?xml version="1.0" encoding="UTF-8"?>\n'
            '<!-- Gateway7 DTM port pinout, for the bottom of the tray, between the four M2 screws. Real size; do not scale.\n'
            '     Looking into a port, latch up. Text: Michroma Regular (SIL Open Font License), converted to outlines. Solid fill. -->\n'
            '<svg xmlns="http://www.w3.org/2000/svg" width="%.3fmm" height="%.3fmm" viewBox="0 0 %.4f %.4f">\n'
            '<g fill="#000000" fill-rule="evenodd" stroke="none">\n%s\n</g>\n</svg>\n' % (AW, AH, AW, AH, '\n'.join(paths)))
print('wrote %s  (%.1f x %.1f mm)' % (os.path.relpath(svg), AW, AH))

# ---- preview PNG -----------------------------------------------------------------------------------
PX_MM, M = 24, 2.0
im = Image.new('L', (int((AW + 2 * M) * PX_MM), int((AH + 2 * M) * PX_MM)), 255)
dr = ImageDraw.Draw(im)
tp = lambda c: [((x + M) * PX_MM, (AH - y + M) * PX_MM) for x, y in c]
for poly in sorted(getattr(art, 'geoms', [art]), key=lambda g: -g.area):   # big first: islands in holes stay
    dr.polygon(tp(poly.exterior.coords), fill=0)
    for i in poly.interiors: dr.polygon(tp(i.coords), fill=255)
png = os.path.join(OUT, 'gw7-pinout-preview.png')
im.save(png, optimize=True); print('wrote', os.path.relpath(png))
