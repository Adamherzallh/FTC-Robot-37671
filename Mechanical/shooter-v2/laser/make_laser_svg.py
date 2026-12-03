import sys, numpy as np, trimesh
from shapely.geometry import Polygon
src, out = sys.argv[1], sys.argv[2]
m = trimesh.load(src, force='mesh')
s = m.section(plane_origin=[0, 0, 1.5], plane_normal=[0, 0, 1])
pl, _ = s.to_planar(to_2D=np.eye(4))
polys = list(pl.polygons_full)
assert len(polys) == 1, len(polys)
p = polys[0]
minx, miny, maxx, maxy = p.bounds
W, H = maxx - minx, maxy - miny
def path(coords):
    pts = [(x - minx, maxy - y) for x, y in coords]          # SVG y runs down; keep the part's orientation as seen from +z
    return 'M' + ' L'.join(f'{x:.3f},{y:.3f}' for x, y in pts[:-1]) + ' Z'
d = [path(p.exterior.coords)] + [path(i.coords) for i in p.interiors]
svg = (f'<svg xmlns="http://www.w3.org/2000/svg" width="{W:.3f}mm" height="{H:.3f}mm" viewBox="0 0 {W:.3f} {H:.3f}">\n'
       + ''.join(f'<path d="{x}" fill="none" stroke="#ff0000" stroke-width="0.1"/>\n' for x in d) + '</svg>\n')
open(out, 'w').write(svg)
print(f'{W:.1f} x {H:.1f} mm, {len(p.interiors)} holes')
for i in p.interiors:
    q = Polygon(i); b = q.bounds; print('  hole', round(q.centroid.x - minx, 1), round(maxy - q.centroid.y, 1), round(b[2]-b[0], 2), 'x', round(b[3]-b[1], 2))
