"""Lay the v4 STLs flat for printing (run once, right after export_v4), and check that each mesh is closed.

    py -I orient_v4.py            # orient every STL in print-v4/ in place
    py -I orient_v4.py --check    # report only: size, triangles, open edges, area on the bed

Fusion exports in model coordinates (x = shaft). Each rule maps model axes to print axes.
"""
import struct, sys
from pathlib import Path

FOLDER = Path(__file__).resolve().parent / 'print-v4'
# print (X, Y, Z) taken from model axes; a leading '-' flips the sign. All are proper rotations.
X_UP = ('y', 'z', 'x')              # the model's -x face on the bed
X_DOWN = ('z', 'y', '-x')           # the model's +x face on the bed
BACK_DOWN = ('x', 'z', '-y')        # the model's +y face on the bed
RULES = {
    'side-plate-minus-x.stl': X_DOWN,   # inner face down, pegs up
    'side-plate-plus-x.stl': X_UP,      # inner face down, bosses and pegs up
    'feed-backstop.stl': BACK_DOWN,
    'wheel-sleeve.stl': X_DOWN,         # wide end down
}
STAMP = b'shooter v4 oriented'


def read(path):
    data = path.read_bytes()
    n = struct.unpack_from('<I', data, 80)[0]
    if len(data) != 84 + 50 * n:
        raise ValueError(f'{path.name}: not a binary STL')
    tris = []
    for i in range(n):
        v = struct.unpack_from('<12f', data, 84 + 50 * i)
        tris.append([v[3:6], v[6:9], v[9:12]])
    return data[:80], tris


def write(path, tris):
    out = bytearray(STAMP.ljust(80, b' '))
    out += struct.pack('<I', len(tris))
    for t in tris:
        (ax, ay, az), (bx, by, bz), (cx, cy, cz) = t
        ux, uy, uz, vx, vy, vz = bx - ax, by - ay, bz - az, cx - ax, cy - ay, cz - az
        nx, ny, nz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
        length = (nx * nx + ny * ny + nz * nz) ** 0.5 or 1.0
        out += struct.pack('<12fH', nx / length, ny / length, nz / length, *t[0], *t[1], *t[2], 0)
    path.write_bytes(bytes(out))


def orient(tris, rule):
    pick = [('xyz'.index(a[-1]), -1.0 if a.startswith('-') else 1.0) for a in rule]
    moved = [[tuple(v[i] * s for i, s in pick) for v in t] for t in tris]
    lo = [min(v[k] for t in moved for v in t) for k in range(3)]
    hi = [max(v[k] for t in moved for v in t) for k in range(3)]
    off = ((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2])
    return [[tuple(v[k] - off[k] for k in range(3)) for v in t] for t in moved]


def report(path, tris):
    size = [max(v[k] for t in tris for v in t) - min(v[k] for t in tris for v in t) for k in range(3)]
    edges = {}
    for t in tris:
        p = [tuple(round(c, 3) for c in v) for v in t]
        for a, b in ((p[0], p[1]), (p[1], p[2]), (p[2], p[0])):
            if a != b:
                edges[(a, b)] = edges.get((a, b), 0) + 1
    open_edges = sum(1 for (a, b), n in edges.items() if edges.get((b, a), 0) != n)
    zmin = min(v[2] for t in tris for v in t)
    bed, volume = 0.0, 0.0
    for t in tris:
        (ax, ay, az), (bx, by, bz), (cx, cy, cz) = t
        volume += (ax * (by * cz - bz * cy) - ay * (bx * cz - bz * cx) + az * (bx * cy - by * cx)) / 6
        if max(az, bz, cz) < zmin + 0.01:
            bed += abs((bx - ax) * (cy - ay) - (by - ay) * (cx - ax)) / 2
    print(f'{path.name:30s} {size[0]:7.2f} x {size[1]:7.2f} x {size[2]:7.2f} mm  {len(tris):6d} tris  '
          f'open edges {open_edges}  volume {volume / 1000:7.2f} cm3  on bed {bed:8.1f} mm2')


def main():
    check_only = '--check' in sys.argv
    files = sorted(FOLDER.glob('*.stl'))
    if not files:
        raise SystemExit(f'no STL files in {FOLDER}')
    for path in files:
        header, tris = read(path)
        if not check_only and not header.startswith(STAMP):
            tris = orient(tris, RULES.get(path.name, X_UP))
            write(path, tris)
        report(path, tris)


if __name__ == '__main__':
    main()
