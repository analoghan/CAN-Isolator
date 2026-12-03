# Laser-engraving jigs for the GW7 and GW8 housings on an xTool F1 Ultra (needs: trimesh manifold3d shapely lxml).
#   adapter: screws to the bed's M4 grid (35 mm pitch); carries one round and one diamond-flat pin.
#   nest:    sits on the pins; pocket A holds a housing back-side down (front port faces up),
#            pocket B holds one front-side down (back port faces up). B's floor is raised so both
#            engraving faces end up at the same height: one focus for the whole job.
# Pockets are the housing's drop-in outline: at every height, the outline of all of the part at or below it,
# so the part goes in straight down, rests on its long wall and is located by the side walls.
# Run: python laser_jig_gw7.py [GW7|GW8]   -> <housing dir>/laser_jig/*.stl, *.3mf, assembly_preview.stl
# Both nests sit on the same adapter (GW7's); the GW8 run checks that and writes only its nest.
import os, sys, numpy as np, trimesh, shapely
from shapely.geometry import Polygon
from shapely.ops import unary_union
from shapely import affinity

HERE = os.path.dirname(os.path.abspath(__file__))
NAME = (sys.argv[1] if len(sys.argv) > 1 else 'GW7').upper()
HOUSINGS = {   # housing exports (pins + mid bolts) and the M3 head positions in the top (housing x, y)
    'GW7': dict(dir='Gateway7', heads=[(x, y) for x in (26.36, 83.84, 141.32) for y in (13.58, -25.8)]),
    'GW8': dict(dir='Gateway8', heads=[(x, y) for x in (26.36, 141.32) for y in (23.18, -25.8)] + [(73.84, 23.18), (83.84, -25.8)]),
}
HC = HOUSINGS[NAME]; ROOT = os.path.join(HERE, '..', '..', HC['dir'])
SRC = os.path.join(ROOT, 'housing_pins_bolts'); OUT = os.path.join(ROOT, 'laser_jig'); os.makedirs(OUT, exist_ok=True)

# ---- parameters (mm) -------------------------------------------------------------------------
CLR = 0.35          # pocket clearance per side
WALL_H = 12.0       # pocket wall height above each floor
FLOOR_A = 3.0       # floor under pocket A
STEP = 0.5          # vertical resolution of the drop-in outline
WALL = 5.0          # outer wall / web between pockets
HEAD = dict(d=5.8, z0=5.45, z1=8.6)   # M3 socket heads in the top's counterbores, allowed to stand 0.65 proud
GRID = 35.0         # bed thread pitch
ADP_T = 8.0; CB_D = 8.6; CB_DEPTH = 4.5; M4_CLR = 4.5     # adapter plate, counterbores for M4 SHCS
ADP_HOLES = [(x, y) for x in (-70, -35, 0, 35, 70) for y in (-35, 0, 35)]
PIN_D = 6.0; PIN_H = 5.0; PIN_CLR = 0.25; PINS = [(-77.5, 17.5), (77.5, 17.5)]  # round (left), diamond (right); under solid nest ends, clear of the counterbores

def cyl(x, y, z0, z1, d, axis='z', n=96):
    c = trimesh.creation.cylinder(radius=d / 2, height=z1 - z0, sections=n)
    c.apply_translation([0, 0, (z0 + z1) / 2])
    if axis == 'y': c.apply_transform(trimesh.transformations.rotation_matrix(-np.pi / 2, [1, 0, 0]))  # z -> y
    c.apply_translation([x, y, 0] if axis == 'z' else [x, 0, y]); return c

def ext(poly, z0, z1):
    poly = shapely.set_precision(poly, 0.01)          # 0.01 mm grid: no near-coincident vertices to pinch in STL
    return trimesh.creation.extrude_polygon(poly, z1 - z0).apply_translation([0, 0, z0])

U = lambda ms: trimesh.boolean.union(ms, engine='manifold')
D = lambda a, bs: trimesh.boolean.difference([a] + list(bs), engine='manifold')

# ---- housing in its two poses (plan X = housing x, plan Y = housing z, Z = height above pocket floor) --
heads = [cyl(x, y, HEAD['z0'], HEAD['z1'], HEAD['d']) for x, y in HC['heads']]
part = U([trimesh.load(os.path.join(SRC, NAME + f)) for f in ('_Tray_pins_bolts.stl', '_Top_pins_bolts.stl')] + heads)
assert part.is_volume                                   # one clean solid: housing + screw heads
Y0, Y1 = part.bounds[0][1], part.bounds[1][1]
pose = {'A': lambda h: Y1 - h,      # back (+y) down
        'B': lambda h: Y0 + h}      # front (-y) down

FLIP = {'A': 1, 'B': -1}             # real rotations about x: A maps housing z -> plan +Y, B maps it to plan -Y

def section(yplane, f):
    s = part.section(plane_origin=[0, yplane, 0], plane_normal=[0, 1, 0])
    if s is None: return None
    ps = [Polygon(np.c_[e[:, 0], f * e[:, 2]]) for e in s.discrete if len(e) > 3]
    parts = []
    for p in ps:
        q = p.buffer(0)                                # may split into several pieces; keep every one, filled
        parts += [Polygon(g.exterior) for g in getattr(q, 'geoms', [q]) if g.geom_type == 'Polygon' and g.area > 0.01]
    if not parts: return None
    u = unary_union(parts)                             # tray U + top slab can enclose the hollow interior:
    return unary_union([Polygon(g.exterior) for g in getattr(u, 'geoms', [u])])   # fill it, the jig can't get inside

def dropin_layers(k):
    # The part goes in straight down: a point that ends at height p passes every height above p.
    # So jig material at height z is safe only if no part of the housing ends below z in that column:
    # the cavity of each layer is the outline of all of the part at or below the layer's top.
    # That outline only grows upward, so the pocket walls never overhang.
    base = np.arange(0, WALL_H, STEP)
    hs = np.unique(np.r_[base + 0.01, base + STEP / 2, base + STEP - 0.001])   # incl. each layer's top
    secs = [section(pose[k](h), FLIP[k]) for h in hs]
    acc, out, i = None, [], 0
    for L in base:
        while i < len(hs) and hs[i] <= L + STEP + 1e-9:
            if secs[i] is not None: acc = secs[i] if acc is None else unary_union([acc, secs[i]])
            i += 1
        out.append((L, acc))
    for (l0, a), (l1, b) in zip(out, out[1:]):       # each layer must fit inside the one above (no overhangs)
        assert a is None or b is None or a.difference(b).area < 1e-6, (k, l0)
    return out

# engraving faces: the highest large flat upward face on the ports, from the mesh
def face_height(k):
    sgn = -1 if k == 'A' else 1
    n = part.face_normals[:, 1] * sgn; up = n > 0.999
    h = (Y1 - part.triangles_center[:, 1]) if k == 'A' else (part.triangles_center[:, 1] - Y0)
    ports = up & (part.triangles_center[:, 2] > 8.5) & (part.triangles_center[:, 0] > 28) & (part.triangles_center[:, 0] < 140)
    vals, inv = np.unique(h[ports].round(2), return_inverse=True)
    area = np.bincount(inv, part.area_faces[ports]); big = area >= 300           # topmost large flat face = shroud outside
    i = np.where(big)[0][np.argmax(vals[big])]; return float(vals[i]), float(area[i])
HA, aA = face_height('A'); HB, aB = face_height('B')
FLOOR_B = FLOOR_A + HA - HB
print('engrave faces: A %.2f (%.0f mm2), B %.2f (%.0f mm2); floor B %.2f; both at %.2f above adapter' % (HA, aA, HB, aB, FLOOR_B, FLOOR_A + HA))

# ---- nest ------------------------------------------------------------------------------------
LA, LB = dropin_layers('A'), dropin_layers('B')
outA = unary_union([p for _, p in LA]); outB = unary_union([p for _, p in LB])
wA = outA.bounds; wB = outB.bounds
# place: pocket A at +Y with its ports toward +Y; pocket B at -Y with its ports toward -Y; centred on the adapter
gap = WALL + 2 * CLR
dyB = -(wB[3] - wA[1]) - gap           # B's max Y sits 'gap' below A's min Y
cx = -(wA[0] + wA[2]) / 2
spanY = (wA[3], wB[1] + dyB); cy = -(spanY[0] + spanY[1]) / 2
TA = lambda g: affinity.translate(g, cx, cy); TB = lambda g: affinity.translate(g, cx, cy + dyB)
allout = unary_union([TA(outA), TB(outB)]).buffer(CLR + WALL, join_style=2)
box = allout.envelope.buffer(0)
topA, topB = FLOOR_A + WALL_H, FLOOR_B + WALL_H
nest = U([ext(TA(outA).buffer(CLR + WALL, join_style=2).envelope, 0, topA),
          ext(TB(outB).buffer(CLR + WALL, join_style=2).envelope, 0, topB),
          ext(box, 0, min(topA, topB))])
cut = []
for (L, T, fl) in ((LA, TA, FLOOR_A), (LB, TB, FLOOR_B)):
    for h, p in L:
        if p is not None: cut.append(ext(T(p).buffer(CLR, join_style=1), fl + h, fl + h + (STEP if h + STEP < WALL_H else 5)))
# underside: round pin hole and diamond slot (slot along X), with lead-in
for i, (x, y) in enumerate(PINS):
    if i == 0: cut.append(cyl(x, y, -1, PIN_H + 0.8, PIN_D + 2 * PIN_CLR))
    else: cut.append(ext(shapely.box(x - PIN_D / 2 - 2, y - PIN_D / 2 - PIN_CLR, x + PIN_D / 2 + 2, y + PIN_D / 2 + PIN_CLR), -1, PIN_H + 0.8))
    cut.append(trimesh.creation.cone(radius=PIN_D / 2 + 1.0, height=PIN_D / 2 + 1.0).apply_transform(
        trimesh.transformations.rotation_matrix(np.pi, [1, 0, 0])).apply_translation([x, y, PIN_D / 2 + 0.6]))
nest = D(nest, cut)
for x, y in PINS:                                       # the pin holes must stay under solid material
    probe = cyl(x, y, 0.5, PIN_H + 1.6, PIN_D + 2 * PIN_CLR + 2.4)
    hole_roof = trimesh.boolean.intersection([nest, probe], engine='manifold').volume
    assert hole_roof > 0.9 * (probe.volume - cyl(x, y, 0.5, PIN_H + 0.8, PIN_D + 2.5).volume) - 5, ('pin hole breaks into a pocket', x, y)

# ---- adapter ---------------------------------------------------------------------------------
nb = box.bounds
assert nb[0] >= -92.5 and nb[1] >= -52.5 and nb[2] <= 92.5 and nb[3] <= 52.5, ('nest overhangs the shared adapter', nb)
adp_poly = shapely.box(-92.5, -52.5, 92.5, 52.5).buffer(3, join_style=1)     # one adapter for every nest
adapter = ext(adp_poly, -ADP_T, 0)
adapter = D(adapter, [cyl(x, y, -ADP_T - 1, 1, M4_CLR) for x, y in ADP_HOLES] + [cyl(x, y, -CB_DEPTH, 1, CB_D) for x, y in ADP_HOLES])
pins = [cyl(PINS[0][0], PINS[0][1], -0.5, PIN_H, PIN_D)]
x, y = PINS[1]; dia = D(cyl(x, y, -0.5, PIN_H, PIN_D), [ext(shapely.box(x - 5, y - 5, x - 1.2, y + 5), -1, PIN_H + 1), ext(shapely.box(x + 1.2, y - 5, x + 5, y + 5), -1, PIN_H + 1)])
pins.append(dia)                       # diamond pin: locates Y only, so X is set by the round pin alone
adapter = U([adapter] + pins)

# ---- placed housings for checking ------------------------------------------------------------
def placed(k, fl, dy):
    m = part.copy()
    f = FLIP[k]; R = np.array([[1, 0, 0, 0], [0, 0, f, 0], [0, -f, 0, 0], [0, 0, 0, 1]], float)
    assert abs(np.linalg.det(R[:3, :3]) - 1) < 1e-9          # a rotation, never a mirror
    m.apply_transform(R)                                      # A: (x,y,z)->(x,z,-y)   B: (x,y,z)->(x,-z,y)
    m.apply_translation([cx, cy + dy, fl - m.bounds[0][2]]); return m
hA, hB = placed('A', FLOOR_A, 0.0), placed('B', FLOOR_B, dyB)
# checks on the real housings (with screw heads): seated without overlap, and a clear path straight up
for n_, h_ in (('A', hA), ('B', hB)):
    for dz in (0.0, 1.0, 5.0, 15.0, 40.0):
        q = trimesh.boolean.intersection([nest, h_.copy().apply_translation([0, 0, dz])], engine='manifold')
        assert (q.volume if len(q.faces) else 0.0) < 0.05, ('housing hits the nest', n_, dz)
    for o_ in (adapter,):
        q = trimesh.boolean.intersection([o_, h_], engine='manifold'); assert (q.volume if len(q.faces) else 0.0) < 0.05, n_
print('checked: both housings seat without overlap and lift straight out')

def stl_safe(m):
    # STL stores float32: rebuild the solid from float32 coordinates so what is written is what was checked
    import manifold3d as mf
    mm = mf.Mesh(vert_properties=np.asarray(m.vertices, np.float32), tri_verts=np.asarray(m.faces, np.uint32))
    mm.merge(); M = mf.Manifold(mm); assert M.status() == mf.Error.NoError, M.status()
    o = M.to_mesh(); return trimesh.Trimesh(np.asarray(o.vert_properties[:, :3], np.float32).astype(float), np.asarray(o.tri_verts), process=True)

nest, adapter = stl_safe(nest), stl_safe(adapter)
outs = [(NAME + '_laser_nest', nest)] + ([('GW7_laser_adapter_F1U', adapter)] if NAME == 'GW7' else [])
for n, m in outs:
    assert m.is_volume, n
    m.export(os.path.join(OUT, n + '.stl')); m.export(os.path.join(OUT, n + '.3mf'))
    back = trimesh.load(os.path.join(OUT, n + '.stl')); assert back.is_volume, n + ' not a closed volume after STL export'
    print(n, 'closed volume after export', back.is_volume, 'bodies', m.body_count, 'size', m.extents.round(1).tolist(), 'vol %.0f cm3' % (m.volume / 1e3))
trimesh.util.concatenate([adapter, nest.copy(), hA, hB]).export(os.path.join(OUT, 'assembly_preview.stl'))
