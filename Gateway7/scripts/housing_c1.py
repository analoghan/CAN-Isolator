# Housing changes for rev C1, applied to the rev C STLs in housing_src/ (needs: pip install trimesh manifold3d).
#   tray: pin holes over BOOT and RESET; four M2 clearance holes with counterbores
#   top:  the four blind 3 mm holes made deeper, for M2 heat-set inserts (3.2 mm OD x 4 mm)
import os, trimesh
H = os.path.dirname(os.path.abspath(__file__)) + '/'; G = H + '../'
def cyl(x, y, z0, z1, d): 
    c = trimesh.creation.cylinder(radius=d / 2, height=z1 - z0, sections=64); c.apply_translation([x, y, (z0 + z1) / 2]); return c
tray = trimesh.load(H + 'housing_src/GW7_Tray_rC.stl'); top = trimesh.load(H + 'housing_src/GW7_Top_rC.stl')
hx = lambda x: x + 9.32
hy = lambda y: 11.0 - y                             # board -> housing coordinates (checked on the LED window and the ports)
cut = [cyl(hx(110.0), hy(y), -7, -4, 2.6) for y in (4.0, 11.4)]          # RESET, BOOT
M2 = [(52.34, 13.356), (52.34, -25.576), (95.07, 13.392), (95.07, -25.612)]   # centers of the holes in the top
for x, y in M2: cut += [cyl(x, y, -7, 2, 2.4), cyl(x, y, -7, -4.2, 4.4)]
t2 = trimesh.boolean.difference([tray] + cut, engine='manifold')
p2 = trimesh.boolean.difference([top] + [cyl(x, y, 1.0, 6.2, 3.0) for x, y in M2], engine='manifold')
for n, a, b in (('GW7_Tray', tray, t2), ('GW7_Top', top, p2)):
    assert b.is_watertight and b.body_count == 1, n
    b.export(G + n + '.stl'); print(n, 'watertight, volume %.2f -> %.2f cm3' % (a.volume / 1e3, b.volume / 1e3), 'size', [round(float(v), 2) for v in b.extents])
