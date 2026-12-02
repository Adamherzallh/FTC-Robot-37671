"""3D renders for booklet-v4 from the Fusion model "shooter v4".
Step 1 (Fusion script, done once): every visible body is exported as STL, in world coordinates, to STL_DIR
with a manifest.json of [component, body, file].  Step 2: this script renders them offscreen (pyvista).
Exploded views move bodies along the x axis (shaft axis) in the render only; the Fusion model is untouched.
Run: py render_3d.py [stl_dir]"""
import json, os, sys
import numpy as np
import pyvista as pv

HERE = os.path.dirname(os.path.abspath(__file__))
STL_DIR = sys.argv[1] if len(sys.argv) > 1 else r'C:\Users\Adamh\AppData\Local\Temp\claude\1d2578dc98200615\8746765b-12ee-4d6b-b395-65edc7e6f113\scratchpad\stl'
OUT = os.path.join(HERE, 'img')
MAN = json.load(open(os.path.join(STL_DIR, 'manifest.json')))

W, H = 1500, 950


def color(comp, name):
    n = name.lower()
    if '(printed)' in n or n.startswith('side plate') or 'pinion 27t' in n: return '#ee8a2c'
    if 'bearing' in n: return '#2f6fc9'
    if 'rhino' in n: return '#2fa354'
    if 'gecko' in n: return '#16a6a0'
    if 'sprocket' in n: return '#4a4a4a'
    if 'chain' in n: return '#1a1a1a'
    if 'goBILDA 1121'.lower() in n: return '#aebccd'
    if 'servo block' in n: return '#8f9aa8'
    if 'servo' in n and 'pinion' not in n: return '#7d4bb5'
    if '5203' in n and 'shaft' not in n: return '#3b3b3f'
    if 'standoff' in n: return '#d9aa32'
    return '#c4c8cc'          # steel: shafts, rods, screws, e-clips, hubs, dowel


_mesh = {}
def mesh(fn):
    if fn not in _mesh:
        _mesh[fn] = pv.read(os.path.join(STL_DIR, fn))
    return _mesh[fn]


def autocrop(path, pad=24):
    from PIL import Image, ImageChops
    im = Image.open(path).convert('RGB')
    bbox = ImageChops.difference(im, Image.new('RGB', im.size, 'white')).getbbox()
    if bbox:
        l, t, r, b = bbox
        im.crop((max(l - pad, 0), max(t - pad, 0), min(r + pad, im.width), min(b + pad, im.height))).save(path)


def render(out, spec, cam_dir, labels=True, zoom=1.0, up=(0, 0, 1), lines=True, title=None):
    """spec: list of (comp_substr, body_substr, (dx, dy, dz), label or None)."""
    pl = pv.Plotter(off_screen=True, window_size=(W, H))
    pl.set_background('white')
    pl.enable_anti_aliasing('ssaa')
    pts, labs, allb = [], [], []
    for comp, bname, fn in MAN:
        hit = None
        for s in spec:
            if s[0] in comp and s[1] in bname:
                hit = s
                break
        if hit is None:
            continue
        m = mesh(fn).copy()
        c0 = np.array(m.center)
        off = np.array(hit[2], float)
        m.translate(off, inplace=True)
        pl.add_mesh(m, color=color(comp, bname), smooth_shading=False, show_edges=False,
                    specular=0.25, specular_power=20, ambient=0.28, diffuse=0.8)
        # thin outline for readability
        edges = m.extract_feature_edges(boundary_edges=False, feature_edges=True, manifold_edges=False, feature_angle=40)
        if edges.n_points:
            pl.add_mesh(edges, color='#222222', line_width=0.8)
        allb.append(m.bounds)
        if lines and np.linalg.norm(off) > 1:
            pl.add_mesh(pv.Line(c0, c0 + off), color='#888888', line_width=1.2, style='wireframe')
        if hit[3] and labels and hit[3] not in labs:
            pts.append(c0 + off)
            labs.append(hit[3])
    b = np.array(allb)
    lo, hi = b[:, [0, 2, 4]].min(0), b[:, [1, 3, 5]].max(0)
    ctr = (lo + hi) / 2
    diag = np.linalg.norm(hi - lo)
    d = np.array(cam_dir, float); d /= np.linalg.norm(d)
    pl.camera_position = [tuple(ctr + d * diag * 1.6), tuple(ctr), up]
    pl.camera.zoom(zoom)
    pl.enable_parallel_projection()
    if pts:
        pl.add_point_labels(np.array(pts), labs, font_size=22, text_color='black', shape='rounded_rect',
                            shape_color='white', shape_opacity=0.85, always_visible=True, point_size=1,
                            render_points_as_spheres=False, margin=2)
    if title:
        pl.add_text(title, position='upper_left', font_size=14, color='black')
    pl.show(screenshot=os.path.join(OUT, out))
    pl.close()
    autocrop(os.path.join(OUT, out))
    print('wrote', out)


def z(*a):
    return a


SPECS = {}

# ---- Stage A: -x assembly -------------------------------------------------
SPECS['exp-A'] = (dict(cam=(-0.55, -1.0, 0.45)), [
    ('Side Plates', 'Side plate -x', (0, 0, 0), 'P3'),
    ('Channels', '(-x)', (-32, 0, 0), 'B1'),
    ('Feed Bearings', 'feed -x', (-62, 0, 0), 'B6'),
    ('Tie Rod', 'Guide pin', (30, 0, 0), 'B16'),
    ('Motor 5203', '5203', (65, 0, 0), 'B5'),
    ('Motor Rotor', 'output shaft', (65, 0, 0), None),
    ('Screws', 'M4x8 motor', (-62, 0, 0), 'H3 x4'),
    ('Screws', 'M5x12 tie rod -x', (-62, 0, 0), 'H1'),
    ('Screws', 'M5x10 + washer front rod -x', (-62, 0, 0), 'H2'),
    ('Tie Rod', 'standoff', (45, 0, 0), 'B15 x2'),
])

# ---- Stage B: hood assembly -----------------------------------------------
SPECS['exp-B'] = (dict(cam=(-0.55, -1.0, 0.55)), [
    ('Hood', 'Hood (printed)', (0, 0, 0), 'P1'),
    ('Hood', 'hood A', (-45, 0, 0), 'B6 A'),
    ('Hood', 'hood D', (45, 0, 0), 'B6 D'),
    ('Hood', 'hood B', (0, 0, -75), 'B6 B'),
    ('Hood', 'hood C', (0, 0, -75), 'B6 C'),
    ('Hood', 'Roller A', (0, 0, 0), 'P2'),
    ('Hood', 'Roller B', (0, 0, 0), None),
    ('Hood', 'Rod A', (60, 0, 0), 'B14'),
    ('Hood', 'Rod B', (60, 0, 0), None),
    ('Hood', 'M4x8 roller', (-45, 0, 0), 'H3 x2'),
    ('Flywheel', 'Shaft 8mm', (95, 0, 0), 'B13'),
    ('Flywheel', 'Rhino', (0, 0, -150), 'B7 x2'),
    ('Flywheel', 'Sonic hub', (55, 0, -150), 'B8'),
    ('Flywheel', 'Wheel sleeve', (-75, 0, -150), 'P7'),
    ('Flywheel', 'Spacer 1.5', (85, 0, -150), 'P8 1.5'),
])

# ---- Stage C: +x assembly -------------------------------------------------
SPECS['exp-C'] = (dict(cam=(0.7, -1.0, 0.5)), [
    ('Channels', '(+x)', (0, 0, 0), 'B2'),
    ('Side Plates', 'Side plate +x', (-40, 0, 0), 'P4'),
    ('Servo Pinion', 'Servo pinion 27T', (-72, 0, 0), 'P6'),
    ('Servo Pinion', 'M4x8 pinion', (-100, 0, 0), 'H3 x4'),
    ('Servo Pinion', 'Hub-shaft', (38, 0, 0), 'B3'),
    ('Servo Block', 'Servo block', (0, 0, 55), None),
    ('Hood Servo', 'Servo 2000', (75, 0, 0), 'B4'),
    ('Screws', 'M4x8 servo block', (-30, 0, 0), 'H3 x3'),
    ('Screws', 'M4x8 servo tab', (115, 0, 0), 'H3 x4'),
    ('Feed Bearings', 'feed +x', (60, 0, 0), 'B6'),
])

# ---- Final exploded: everything -------------------------------------------
def final_spec():
    s = []
    E = -150; A = -85; C = 80; X = 150
    names = [
        # (component, body substring, dx)
        ('Flywheel', 'Sprocket', E), ('Flywheel', 'Spacer 7.2', E), ('Flywheel', 'Spacer 5.6', E),
        ('Feed Wheel', 'Sprocket', E), ('Feed Wheel', 'Spacer 26.1', E),
        ('Motor Rotor', 'Sprocket', E), ('Motor Rotor', 'Spacer 9.1', E),
        ('Chain', 'Chain', E), ('Feed Chain', 'Chain', E),
        ('Channels', '(-x)', A), ('Side Plates', 'Side plate -x', A), ('Motor 5203', '5203', A), ('Motor Rotor', 'output shaft', A),
        ('Screws', 'M4x8 motor', A), ('Screws', 'tie rod -x', A), ('Screws', 'front rod -x', A),
        ('Tie Rod', 'Guide pin', A), ('Feed Bearings', 'feed -x', A), ('Side Bearings', 'side -x', A), ('Flywheel', 'Spacer 4 mm', A),
        ('Channels', '(+x)', C), ('Side Plates', 'Side plate +x', C), ('Servo Pinion', '', C), ('Hood Servo', '', C),
        ('Servo Block', '', C), ('Screws', 'M4x8 servo', C), ('Screws', 'tie rod +x', C), ('Screws', 'front rod +x', C),
        ('Feed Bearings', 'feed +x', C), ('Side Bearings', 'side +x', C), ('Flywheel', 'Spacer 4.5', C),
    ]
    for comp, nm, dx in names:
        s.append((comp, nm, (dx, 0, 0), None))
    # e-clips: (1) are the +x ones
    s.append(('Flywheel', 'E-clip 2106 8mm REX (1)', (X, 0, 0), None))
    s.append(('Feed Wheel', 'E-clip 2106 8mm REX feed (1)', (X, 0, 0), None))
    s.append(('Flywheel', 'E-clip 2106 8mm REX', (E - 20, 0, 0), None))
    s.append(('Feed Wheel', 'E-clip 2106 8mm REX feed', (E - 20, 0, 0), None))
    # middle (stage B + feed shaft + backstop + standoffs)
    for comp, nm in [('Hood', ''), ('Flywheel', ''), ('Feed Wheel', ''), ('Feed Backstop', ''), ('Tie Rod', 'standoff')]:
        s.append((comp, nm, (0, 0, 0), None))
    return s


SPECS['exp-D'] = (dict(cam=(-0.3, -1.0, 0.45)), final_spec())

# ---- assembled ------------------------------------------------------------
ALL = [('', '', (0, 0, 0), None)]
SPECS['final-a'] = (dict(cam=(-1.2, -0.9, 0.7)), ALL)
SPECS['final-b'] = (dict(cam=(1.2, -0.9, 0.7)), ALL)


def stack(prefix_comp, order, wheels=()):
    """order: list of (comp, body substring, label); explode by index."""
    s = []
    for i, (comp, nm, lab) in enumerate(order):
        dz = -130 if any(w in nm for w in wheels) else 0
        s.append((comp, nm, (i * 13.0, 0, dz), lab))
    return s


SPECS['exp-flywheel'] = (dict(cam=(-0.25, -1.0, 0.35)), stack('Flywheel', [
    ('Flywheel', 'E-clip 2106 8mm REX', '1'),
    ('Flywheel', 'feed drive', '2'),
    ('Flywheel', 'Spacer 7.2', '3'),
    ('Flywheel', 'Sprocket 3302-4008-0014 (flywheel)', '4'),
    ('Flywheel', 'Spacer 5.6', '5'),
    ('Side Bearings', 'side -x', '6'),
    ('Flywheel', 'Spacer 4 mm', '7'),
    ('Hood', 'hood A', '8'),
    ('Hood', 'hood B', '9'),
    ('Flywheel', 'Wheel sleeve', '10'),
    ('Flywheel', 'Rhino 3614-0014-0096 A', '11'),
    ('Flywheel', 'Rhino 3614-0014-0096 B', '12'),
    ('Flywheel', 'Sonic hub', '13'),
    ('Flywheel', 'Spacer 1.5', '14'),
    ('Hood', 'hood C', '15'),
    ('Hood', 'hood D', '16'),
    ('Flywheel', 'Spacer 4.5', '17'),
    ('Side Bearings', 'side +x', '18'),
    ('Flywheel', 'E-clip 2106 8mm REX (1)', '19'),
    ('Flywheel', 'Shaft 8mm', None),
], wheels=('Rhino',)))

SPECS['exp-feed'] = (dict(cam=(-0.25, -1.0, 0.35)), stack('Feed Wheel', [
    ('Feed Wheel', 'E-clip 2106 8mm REX feed', '1'),
    ('Feed Wheel', 'Sprocket', '2'),
    ('Feed Wheel', 'Spacer 26.1', '3'),
    ('Feed Bearings', 'feed -x', '4'),
    ('Feed Wheel', 'Spacer 34', '5'),
    ('Feed Wheel', 'Gecko 3613-4008-0032 1', '6'),
    ('Feed Wheel', 'Gecko 3613-4008-0032 2', '7'),
    ('Feed Wheel', 'Spacer 35.5', '8'),
    ('Feed Bearings', 'feed +x', '9'),
    ('Feed Wheel', 'E-clip 2106 8mm REX feed (1)', '10'),
    ('Feed Wheel', 'Shaft 8mm', None),
]))

ZOOM = {'exp-A': 1.35, 'exp-B': 1.1, 'exp-C': 1.35, 'exp-D': 1.6, 'exp-flywheel': 1.45, 'exp-feed': 1.45, 'final-a': 1.25, 'final-b': 1.25}

if __name__ == '__main__':
    which = sys.argv[2:] or list(SPECS)
    for k in which:
        opt, spec = SPECS[k]
        render('3d-' + k + '.png', spec, opt['cam'], labels=k.startswith('exp'), zoom=ZOOM.get(k, 1.0))




