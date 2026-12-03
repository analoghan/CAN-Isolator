# Renders the Gateway7 housing images in docs/images/ (gateway7-housing.png, gateway7-exploded.png),
# with the port lips coloured and the laser-etched port labels.
#   Port 1 (CAN0, bus A): label 1A, white lip.   Ports 2-6 (CAN1, bus B): labels 1B-5B, black lips.
# Needs: numpy trimesh pillow networkx, and KiCad 10 (for the board, exported with kicad-cli).
# Run: python render_housing7.py            (KICAD = the app's Contents folder, default /Applications/KiCad/KiCad.app/Contents)
# A plain software rasterizer (orthographic, z-buffer), so it runs anywhere without OpenGL.
import os, subprocess, tempfile, numpy as np, trimesh
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
GW7 = os.path.join(HERE, '..')
OUT = os.environ.get('OUT', os.path.join(GW7, '..', 'docs', 'images'))
KICAD = os.environ.get('KICAD', '/Applications/KiCad/KiCad.app/Contents')
FONT = '/System/Library/Fonts/Supplemental/Arial Bold.ttf'

# ---- housing geometry (mm, the STL coordinates) ---------------------------------------------------
PORT_X0, PORT_PITCH, PORT_W = 23.4, 20.32, 19.39     # port 1 outer x start; ports run +x towards USB
PORT_Y0, PORT_Y1 = -21.68, -1.88                     # outer walls; -y is the front face (the laser jig's "Front")
LIP_Z = 25.0                                         # top of each port above this is the coloured lip
FRONT_Z = (7.95, 26.63)                              # front face of a port: base plate top to rim
LABELS = ['1A', '1B', '2B', '3B', '4B', '5B']        # port 1 .. port 6
LABEL_H, LABEL_ZC = 6.5, 16.5                        # cap height and centre height of the etched text

C_TOP = np.array([56, 56, 60]) / 255      # black housing (lifted a little so its shape reads)
C_TRAY = C_TOP
C_BOARD = np.array([46, 122, 70]) / 255
C_LIP = {0: np.array([240, 240, 238]) / 255}          # port 1 white, others black
C_LIP_B = np.array([22, 22, 24]) / 255
C_ETCH = np.array([200, 200, 204]) / 255   # laser mark on black: light grey

def port_of(x):
    i = np.floor((x - PORT_X0) / PORT_PITCH).astype(int)
    inside = (i >= 0) & (i < 6) & ((x - PORT_X0 - i * PORT_PITCH) <= PORT_W)
    return np.where(inside, i, -1)

def top_colours(m):
    c = m.triangles_center
    col = np.tile(C_TOP, (len(m.faces), 1))
    p = port_of(c[:, 0])
    lip = (p >= 0) & (c[:, 2] > LIP_Z) & (c[:, 1] > PORT_Y0 - 0.05) & (c[:, 1] < PORT_Y1 + 0.05)
    col[lip] = C_LIP_B
    col[lip & (p == 0)] = C_LIP[0]
    return col

def board_mesh():
    f = os.path.join(tempfile.mkdtemp(), 'gw7_board.stl')
    subprocess.run([os.path.join(KICAD, 'MacOS', 'kicad-cli'), 'pcb', 'export', 'stl', '--board-only', '-f', '-o', f,
                    os.path.join(GW7, 'DTM4CanGateway7.kicad_pcb')], check=True, capture_output=True)
    b = trimesh.load(f)
    # KiCad's y points down: centre the board on the housing's interior (same as in the housing model)
    top = trimesh.load(os.path.join(GW7, 'GW7_Top.stl'))
    hb = top.bounds; bb = b.bounds
    b.apply_translation([(hb[0][0] + hb[1][0]) / 2 - (bb[0][0] + bb[1][0]) / 2,
                         (hb[0][1] + hb[1][1]) / 2 - (bb[0][1] + bb[1][1]) / 2, 0])
    return b

def label_mask(text, px_per_mm=40):
    font = ImageFont.truetype(FONT, int(LABEL_H * px_per_mm * 1.38))
    l, t, r, btm = font.getbbox(text)
    im = Image.new('L', (r - l + 8, btm - t + 8), 0)
    ImageDraw.Draw(im).text((4 - l, 4 - t), text, fill=255, font=font)
    a = np.asarray(im, float) / 255
    s = LABEL_H / (btm - t)                           # mm per pixel, cap height = LABEL_H
    return a, s

class Cam:
    def __init__(s, eye_dir, width, height, scale, centre):
        d = -np.asarray(eye_dir, float); s.d = d / np.linalg.norm(d)
        r = np.cross(s.d, [0, 0, 1]); s.r = r / np.linalg.norm(r)
        s.u = np.cross(s.r, s.d)
        s.W, s.H, s.k, s.c = width, height, scale, np.asarray(centre, float)
    def project(s, p):                                # -> pixel x, pixel y, depth
        q = p - s.c
        return (s.W / 2 + q @ s.r * s.k, s.H / 2 - q @ s.u * s.k, q @ s.d)
    def unproject(s, px, py, depth):
        return (s.c + np.outer((px - s.W / 2) / s.k, s.r) + np.outer((s.H / 2 - py) / s.k, s.u)
                + np.outer(depth, s.d))

def rasterize(cam, meshes):
    W, H = cam.W, cam.H
    zbuf = np.full((H, W), np.inf); rgb = np.ones((H, W, 3)); nrm = np.zeros((H, W, 3))
    L1 = np.array([-0.45, -0.75, 0.9]); L1 /= np.linalg.norm(L1)
    L2 = np.array([0.8, 0.2, 0.3]); L2 /= np.linalg.norm(L2)
    for m, cols in meshes:
        x, y, z = cam.project(m.vertices)
        n = m.face_normals
        front = (n @ cam.d) < 0
        shade = 0.42 + 0.48 * np.clip(n @ L1, 0, 1) + 0.18 * np.clip(n @ L2, 0, 1)
        fc = np.clip(cols * shade[:, None], 0, 1)
        for fi in np.nonzero(front)[0]:
            a, b, c = m.faces[fi]
            xs = np.array([x[a], x[b], x[c]]); ys = np.array([y[a], y[b], y[c]]); zs = np.array([z[a], z[b], z[c]])
            x0, x1 = max(int(np.floor(xs.min())), 0), min(int(np.ceil(xs.max())), W - 1)
            y0, y1 = max(int(np.floor(ys.min())), 0), min(int(np.ceil(ys.max())), H - 1)
            if x0 > x1 or y0 > y1: continue
            den = (ys[1] - ys[2]) * (xs[0] - xs[2]) + (xs[2] - xs[1]) * (ys[0] - ys[2])
            if abs(den) < 1e-12: continue
            gx, gy = np.meshgrid(np.arange(x0, x1 + 1) + 0.5, np.arange(y0, y1 + 1) + 0.5)
            w0 = ((ys[1] - ys[2]) * (gx - xs[2]) + (xs[2] - xs[1]) * (gy - ys[2])) / den
            w1 = ((ys[2] - ys[0]) * (gx - xs[2]) + (xs[0] - xs[2]) * (gy - ys[2])) / den
            w2 = 1 - w0 - w1
            ins = (w0 >= -1e-6) & (w1 >= -1e-6) & (w2 >= -1e-6)
            if not ins.any(): continue
            zz = w0 * zs[0] + w1 * zs[1] + w2 * zs[2]
            sub = zbuf[y0:y1 + 1, x0:x1 + 1]
            upd = ins & (zz < sub)
            sub[upd] = zz[upd]
            rgb[y0:y1 + 1, x0:x1 + 1][upd] = fc[fi]
            nrm[y0:y1 + 1, x0:x1 + 1][upd] = n[fi]
    return zbuf, rgb, nrm

def etch(cam, zbuf, rgb, nrm, dz=0.0):
    """Paint the labels on the ports' front faces (y = PORT_Y0), after the visibility test."""
    on = np.isfinite(zbuf) & (nrm[..., 1] < -0.99)
    py, px = np.nonzero(on)
    p = cam.unproject(px + 0.5, py + 0.5, zbuf[py, px])
    keep = np.abs(p[:, 1] - PORT_Y0) < 0.08
    py, px, p = py[keep], px[keep], p[keep]
    ports = port_of(p[:, 0])
    shade = (rgb[py, px] / C_TOP).mean(axis=1)        # keep the face's lighting
    for i, text in enumerate(LABELS):
        a, s = label_mask(text)
        sel = ports == i
        xc = PORT_X0 + i * PORT_PITCH + PORT_W / 2
        u = (p[sel, 0] - xc) / s + a.shape[1] / 2      # text reads left to right seen from the front
        v = (LABEL_ZC + dz - p[sel, 2]) / s + a.shape[0] / 2
        ok = (u >= 0) & (u < a.shape[1] - 1) & (v >= 0) & (v < a.shape[0] - 1)
        alpha = np.zeros(sel.sum()); alpha[ok] = a[v[ok].astype(int), u[ok].astype(int)]
        yy, xx = py[sel], px[sel]
        rgb[yy, xx] = rgb[yy, xx] * (1 - alpha[:, None]) + (C_ETCH * shade[sel, None]).clip(0, 1) * alpha[:, None]

def save(rgb, zbuf, path, ss):
    a = np.isfinite(zbuf)
    img = np.dstack([rgb, a]).clip(0, 1)
    im = Image.fromarray((img * 255).astype(np.uint8), 'RGBA')
    im = im.resize((im.width // ss, im.height // ss), Image.LANCZOS)
    im.save(path, optimize=True); print('wrote', os.path.relpath(path, os.getcwd()))

def main(ss=3):
    top = trimesh.load(os.path.join(GW7, 'GW7_Top.stl'))
    tray = trimesh.load(os.path.join(GW7, 'GW7_Tray.stl'))
    tc = top_colours(top); rc = np.tile(C_TRAY, (len(tray.faces), 1))
    eye = [0.42, -1.0, 0.78]
    ctr = (top.bounds[0] + top.bounds[1]) / 2; ctr[2] = 10

    # assembled
    cam = Cam(eye, 1200 * ss, 631 * ss, 7.1 * ss, ctr)
    z, rgb, n = rasterize(cam, [(top, tc), (tray, rc)])
    etch(cam, z, rgb, n)
    save(rgb, z, os.path.join(OUT, 'gateway7-housing.png'), ss)

    # exploded: top raised, board between, tray at the bottom
    board = board_mesh(); bc = np.tile(C_BOARD, (len(board.faces), 1))
    up_top, up_board = 80.0, 34.0
    t2 = top.copy(); t2.apply_translation([0, 0, up_top])
    b2 = board.copy(); b2.apply_translation([0, 0, up_board + 1.6])
    ctr2 = ctr.copy(); ctr2[2] = 44
    cam2 = Cam(eye, 1200 * ss, 1203 * ss, 6.7 * ss, ctr2)
    z, rgb, n = rasterize(cam2, [(t2, tc), (b2, bc), (tray, rc)])
    etch(cam2, z, rgb, n, dz=up_top)
    save(rgb, z, os.path.join(OUT, 'gateway7-exploded.png'), ss)

if __name__ == '__main__':
    main()
