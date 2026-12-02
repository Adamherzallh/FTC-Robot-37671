"""Pictures for the v4 assembly guide, drawn from print-v4/*.stl and the stack positions in build_v4.py.

    py -I make_images.py          # writes img/*.png next to this file

Part pictures show each part in its print orientation (the STLs are already laid flat).
The shaft stacks use x in mm from the -x end of the shaft, the same reference as the e-clip groove table in V4.md.
"""
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import trimesh
from matplotlib.patches import Patch, Rectangle
from PIL import Image, ImageChops, ImageDraw, ImageFont

HERE = Path(__file__).resolve().parent
STL = HERE.parent / 'print-v4'
OUT = HERE / 'img'
OUT.mkdir(exist_ok=True)
ORANGE = (226, 122, 38)
FONT, FONT_B = 'C:/Windows/Fonts/segoeui.ttf', 'C:/Windows/Fonts/segoeuib.ttf'


def font(size, bold=False):
    return ImageFont.truetype(FONT_B if bold else FONT, size)


# ---------------------------------------------------------------- tiny renderer (painter's algorithm)
def render(mesh, az=-35, el=35, size=(900, 680), center=None, px_per_mm=None, ss=2, color=ORANGE, margin=0.07):
    a, e = np.radians(az), np.radians(el)
    rz = np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])
    right, up, fwd = np.array([1.0, 0, 0]), np.array([0, np.sin(e), np.cos(e)]), np.array([0, np.cos(e), -np.sin(e)])
    c = mesh.bounds.mean(axis=0) if center is None else np.asarray(center, float)
    v = (mesh.vertices - c) @ rz.T
    n = mesh.face_normals @ rz.T
    p = np.c_[v @ right, v @ up, v @ fwd]
    nv = np.c_[n @ right, n @ up, n @ fwd]
    tri = p[mesh.faces]
    visible = nv[:, 2] < 0
    light = np.array([-0.45, 0.65, -0.60])
    light /= np.linalg.norm(light)
    shade = 0.28 + 0.72 * np.clip(nv @ light, 0, 1)
    w, h = size[0] * ss, size[1] * ss
    xs, ys = tri[..., 0], tri[..., 1]
    if px_per_mm is None:
        scale = min((1 - 2 * margin) * w / (xs.max() - xs.min()), (1 - 2 * margin) * h / (ys.max() - ys.min()))
        ox, oy = (xs.max() + xs.min()) / 2, (ys.max() + ys.min()) / 2
    else:
        scale, ox, oy = px_per_mm * ss, 0.0, 0.0
    sx, sy = w / 2 + (xs - ox) * scale, h / 2 - (ys - oy) * scale
    img = Image.new('RGB', (w, h), (255, 255, 255))
    d = ImageDraw.Draw(img)
    base = np.array(color, float)
    for i in np.argsort(-tri[..., 2].mean(axis=1)):          # far to near
        if visible[i]:
            col = tuple(int(x) for x in np.clip(base * shade[i], 0, 255))
            d.polygon([(sx[i, 0], sy[i, 0]), (sx[i, 1], sy[i, 1]), (sx[i, 2], sy[i, 2])], fill=col, outline=col)
    return img.resize(size, Image.LANCZOS)


def load(name):
    return trimesh.load(STL / name, force='mesh')


def save_part(stl, out, **kw):
    m = load(stl)
    img = render(m, **kw)
    img.save(OUT / out)
    ext = m.extents
    print(f'{out:26s} {stl:28s} {ext[0]:.1f} x {ext[1]:.1f} x {ext[2]:.1f} mm, {len(m.faces)} tris')


def tile(imgs, labels, out, cols, cell, pad=14, label_h=64, crop=False):
    """Contact sheet. crop=True trims each picture to its content and bottom-aligns it in rows sized to fit."""
    if crop:
        white = Image.new('RGB', imgs[0].size, (255, 255, 255))
        imgs = [im.crop(ImageChops.difference(im, white).getbbox()) for im in imgs]
    rows = -(-len(imgs) // cols)
    row_h = [max(im.size[1] for im in imgs[r * cols:(r + 1) * cols]) if crop else cell[1] for r in range(rows)]
    w, h = cols * (cell[0] + pad) + pad, sum(row_h) + rows * (label_h + pad) + pad
    sheet = Image.new('RGB', (w, h), (255, 255, 255))
    d = ImageDraw.Draw(sheet)
    y = pad
    for r in range(rows):
        for c in range(cols):
            i = r * cols + c
            if i >= len(imgs):
                break
            x = pad + c * (cell[0] + pad)
            im = imgs[i] if crop else imgs[i].resize(cell, Image.LANCZOS)
            sheet.paste(im, (x + (cell[0] - im.size[0]) // 2, y + row_h[r] - im.size[1]))
            for k, line in enumerate(labels[i].split('\n')):
                d.text((x + cell[0] / 2, y + row_h[r] + 4 + 26 * k), line, fill=(30, 30, 30),
                       font=font(22, bold=(k == 0)), anchor='mt')
        y += row_h[r] + label_h + pad
    sheet.save(OUT / out)


# ---------------------------------------------------------------- printed parts
def part_pictures():
    save_part('hood.stl', 'hood.png', az=-40, el=38)
    save_part('roller-x2.stl', 'roller.png', az=-35, el=22, size=(520, 680))
    save_part('side-plate-minus-x.stl', 'side-plate-minus-x.png', az=-30, el=52)
    save_part('side-plate-plus-x.stl', 'side-plate-plus-x.png', az=-30, el=52)
    save_part('feed-backstop.stl', 'feed-backstop.png', az=-35, el=30)
    save_part('servo-pinion-27T-m2.stl', 'pinion.png', az=-35, el=40)
    save_part('wheel-sleeve.stl', 'wheel-sleeve.png', az=-35, el=22, size=(520, 680))

    spacers = [('spacer-1p5mm.stl', '1.5', 'flywheel'), ('spacer-4mm.stl', '4', 'flywheel'),
               ('spacer-4p5mm.stl', '4.5', 'flywheel'), ('spacer-5p6mm.stl', '5.6', 'flywheel'),
               ('spacer-7p2mm.stl', '7.2', 'flywheel'), ('spacer-9p1mm.stl', '9.1', 'motor'),
               ('spacer-26p1mm.stl', '26.1', 'feed'), ('spacer-34mm.stl', '34', 'feed'),
               ('spacer-35p5mm.stl', '35.5', 'feed'), ('spacer-1p3mm-spare.stl', '1.3', 'spare for 1.5'),
               ('spacer-4p2mm-spare.stl', '4.2', 'spare for 4.5')]
    imgs, labels = [], []
    for f, mm, where in spacers:
        m = load(f)
        m.apply_translation(-np.array([m.bounds.mean(axis=0)[0], m.bounds.mean(axis=0)[1], m.bounds[0][2]]))
        imgs.append(render(m, az=-35, el=28, size=(220, 560), center=(0, 0, 21), px_per_mm=12))
        labels.append(f'{mm} mm\n{where}')
    tile(imgs, labels, 'spacers.png', cols=6, cell=(220, 560), crop=True)
    print('spacers.png')

    coupons = [('coupon-bearing-seats.stl', 'Bearing seats', 'dots: 14.0 / 14.2 / 14.4'),
               ('coupon-hook-gaps.stl', 'Hook gaps', 'dots: 0.05 / 0.30'),
               ('coupon-roller-bores.stl', 'Roller bores', 'dots: 6.8 / 7.0 / 7.2')]
    imgs = [render(load(f), az=-35, el=42, size=(560, 420)) for f, _, _ in coupons]
    tile(imgs, [f'{a}\n{b}' for _, a, b in coupons], 'coupons.png', cols=3, cell=(560, 420))
    print('coupons.png')


# ---------------------------------------------------------------- shaft stacks
PRINTED, BOUGHT, CLIP, FRAME, HOOD = '#e8873a', '#5b8db8', '#c0392b', '#9aa0a6', '#f3d2b3'
KIND_COLOR = {'printed': PRINTED, 'bought': BOUGHT, 'clip': CLIP, 'frame': FRAME, 'hood': HOOD}
X0 = -125.0                                               # -x end of both shafts


def stack_figure(items, context, shaft_end, out, title, label_at=None):
    """items: (number, [(x0, x1, kind, height)]); context: (name, x0, x1, kind, level 1-2, ha); label_at: {number: x}."""
    label_at = label_at or {}
    fig, ax = plt.subplots(figsize=(11, 3.7), dpi=200)
    ax.add_patch(Rectangle((0, -2), shaft_end - X0, 4, fc='#333333', ec='none', zorder=1))
    for k, (n, segs) in enumerate(items):
        xc = np.mean([(s[0] + s[1]) / 2 - X0 for s in segs])
        lx = label_at[n] - X0 if n in label_at else xc
        for x0, x1, kind, h in segs:
            ax.add_patch(Rectangle((x0 - X0, -h / 2), x1 - x0, h, fc=KIND_COLOR[kind], ec='#222222', lw=0.5, zorder=2))
        top = max([s[3] / 2 for s in segs if s[0] - X0 <= lx <= s[1] - X0] or [max(s[3] for s in segs) / 2])
        lvl = 20 + 7 * (k % 3)
        ax.plot([lx, lx], [top, lvl - 1], color='#555555', lw=0.5, zorder=0)
        ax.text(lx, lvl, str(n), ha='center', va='bottom', fontsize=11, fontweight='bold')
    for name, x0, x1, kind, level, ha in context:
        ax.add_patch(Rectangle((x0 - X0, -34), x1 - x0, 9, fc=KIND_COLOR[kind], ec='#222222', lw=0.5, zorder=2))
        xc = (x0 + x1) / 2 - X0
        ax.plot([xc, xc], [-35, -34 - 5 * level], color='#555555', lw=0.5)
        ax.text(xc, -34.5 - 5 * level, name, ha={'l': 'left', 'r': 'right', 'c': 'center'}[ha], va='top', fontsize=9)
    ax.set_xlim(-3, shaft_end - X0 + 3)
    ax.set_ylim(-58, 50)
    ax.set_yticks([])
    ax.set_xlabel('mm from the -x end of the shaft (radial sizes not to scale)', fontsize=10)
    for s in ('left', 'right', 'top'):
        ax.spines[s].set_visible(False)
    ax.legend(handles=[Patch(fc=PRINTED, ec='#222', label='printed'), Patch(fc=BOUGHT, ec='#222', label='bought'),
                       Patch(fc=CLIP, ec='#222', label='e-clip'), Patch(fc=FRAME, ec='#222', label='channel web'),
                       Patch(fc=HOOD, ec='#222', label='hood')], loc='upper right', ncol=5, fontsize=9, frameon=False,
              bbox_to_anchor=(1.0, 1.12))
    ax.set_title(title, loc='left', fontsize=12, fontweight='bold', pad=14)
    fig.tight_layout()
    fig.savefig(OUT / out)
    plt.close(fig)
    print(out)


def stacks():
    p, b, c = 'printed', 'bought', 'clip'
    fly = [
        (1, [(-123.6, -122.9, c, 12)]),
        (2, [(-122.9, -114.9, b, 9), (-114.9, -112.1, b, 15)]),
        (3, [(-112.1, -104.9, p, 10)]),
        (4, [(-104.9, -102.1, b, 15), (-102.1, -94.1, b, 9)]),
        (5, [(-94.1, -88.5, p, 10)]),
        (6, [(-88.5, -87.5, b, 15), (-87.5, -83.5, b, 14)]),
        (7, [(-83.5, -79.5, p, 10)]),
        (8, [(-79.5, -78.5, b, 15), (-78.5, -74.5, b, 14)]),
        (9, [(-74.5, -70.5, b, 14), (-70.5, -69.5, b, 15)]),
        (10, [(-69.5, -68.0, p, 10), (-68.0, -4.0, p, 14)]),
        (11, [(-68.0, -36.0, b, 30)]),
        (12, [(-36.0, -4.0, b, 30)]),
        (13, [(-4.0, 4.0, b, 20)]),
        (14, [(4.0, 5.5, p, 10)]),
        (15, [(5.5, 6.5, b, 15), (6.5, 10.5, b, 14)]),
        (16, [(10.5, 14.5, b, 14), (14.5, 15.5, b, 15)]),
        (17, [(15.5, 20.0, p, 10)]),
        (18, [(20.0, 24.0, b, 14), (24.0, 25.0, b, 15)]),
        (19, [(25.0, 25.7, c, 12)]),
    ]
    ctx = [('-x channel web', -87.5, -85.0, 'frame', 1, 'r'), ('-x plate', -85.0, -81.0, 'printed', 2, 'l'),
           ('hood (both sides)', -80.3, 17.5, 'hood', 1, 'c'), ('+x plate', 18.5, 21.5, 'printed', 1, 'r'),
           ('+x channel web', 21.5, 24.0, 'frame', 2, 'r')]
    stack_figure(fly, ctx, 27.0, 'stack-flywheel.png', 'Flywheel shaft, 152 mm: parts in order from the -x end',
                 label_at={10: -68.0})
    feed = [
        (1, [(-123.6, -122.9, c, 12)]),
        (2, [(-122.9, -114.9, b, 9), (-114.9, -112.1, b, 15)]),
        (3, [(-112.1, -86.0, p, 10)]),
        (4, [(-86.0, -85.0, b, 15), (-85.0, -81.0, b, 14)]),
        (5, [(-81.0, -47.0, p, 10)]),
        (6, [(-47.0, -32.0, b, 28)]),
        (7, [(-32.0, -17.0, b, 28)]),
        (8, [(-17.0, 18.5, p, 10)]),
        (9, [(18.5, 22.5, b, 14), (22.5, 23.5, b, 15)]),
        (10, [(23.5, 24.2, c, 12)]),
    ]
    ctx = [('-x plate', -85.0, -81.0, 'printed', 1, 'c'), ('+x plate and boss', 18.5, 22.5, 'printed', 1, 'r')]
    stack_figure(feed, ctx, 25.5, 'stack-feed.png', 'Feed shaft, 150.5 mm: parts in order from the -x end')


if __name__ == '__main__':
    stacks()
    part_pictures()
