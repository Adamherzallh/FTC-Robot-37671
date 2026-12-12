"""Outer side covers for the Starter Bot mount. Run: py side_covers.py
Makes laser/side-cover-left-3mm.svg/.dxf, side-cover-right-3mm.svg/.dxf and side-covers.step (covers + standoffs, Transfer frame, mm).
Frame: x rearward, y right(+), z up, robot centre line y = -2, floor z = -35.64."""
import math, os, cadquery as cq, shapely
from shapely.geometry import Polygon, Point
HERE = os.path.dirname(os.path.abspath(__file__))
T = 3.0                         # sheet; material not chosen yet
CY = -2.0                       # robot centre line
OUT = 226.7                     # outer face from centre: wheels (moved 5 mm in) reach 221.4..221.7, 2 mm gap to the cover; the 18 in limit is 228.6
X0, X1, ZTOP, ZLOW = -361., 80., 215., -5.   # front edge x -361: just inside the 18 in line (x -361.4, rear pod screws at +95.8); bottom 30.6 above the floor
OUTLINE = [(X0, ZLOW), (X1, ZLOW), (X1, 170.), (-255., 170.), (-255., ZTOP), (-345., ZTOP), (-345., 140.), (X0, 140.)]   # raised over the stowed intake arms (top z 206)
INTAKE = (-340., 61.)           # front support: M4 standoff off the intake's shaft support angle (below the arm sweep)
SUP_OUT = {-1: -132., 1: 128.}  # outer faces of the intake support angles (y)
HUB = {-1: (-104., 93.5), 1: (-80., 93.5)}
HUB_FLANGE = {-1: -128.6, 1: 124.6}   # outer face of the hub corner flanges (y)
FRONT = (-184., 96.)            # new 4.3 hole in each side frame for the front standoff
FRAME_OUT = {-1: -104., 1: 100.}
RAIL = (-87., 16.)              # existing 4 mm rail hole, nothing inside the channel there; holds the cover's bottom edge
RAIL_OUT = {-1: -182., 1: 178.}  # rail outer faces (y)
SKIP = {1: (64, -44)}           # right hub corner x -16, z 49.5 hits the right rear tyre: it keeps its stock M3x14
corners = lambda side: [(a, b) for a in (-64, 64) for b in (-44, 44) if SKIP.get(side) != (a, b)]
def outline():
    return Polygon(OUTLINE).buffer(-10, join_style=1).buffer(10, join_style=1).buffer(5, join_style=1).buffer(-5, join_style=1)   # R10 outside, R5 inside corners
def holes(side):
    hx, hz = HUB[side]
    return [((hx+a, hz+b), 3.4) for a, b in corners(side)] + [(FRONT, 4.3), (RAIL, 4.3), (INTAKE, 4.3)]
RIM, WEB, BOSS, TRI, RC = 12., 14., 11., 64., 3.0   # truss cutouts: edge rim, web between triangles, solid ring around each hole, triangle side, corner radius
def cutouts(side):
    """Triangle truss windows: equilateral grid, solid rim along the edge and round every hole, R2.5 corners."""
    from shapely.geometry import Polygon as Pg
    from shapely.ops import unary_union
    keep = outline().buffer(-RIM).difference(unary_union([Point(*c).buffer(r/2 + BOSS, quad_segs=6) for c, r in holes(side)]))
    h = TRI*math.sqrt(3)/2; out = []
    for j in range(int((ZTOP-ZLOW)/h) + 2):
        z0 = ZLOW + j*h
        for i in range(-2, int((X1-X0)/TRI*2) + 4):
            x = X0 + i*TRI/2 + (TRI/4 if j % 2 else 0)
            up = (i + j) % 2 == 0
            t = Pg([(x-TRI/2, z0), (x+TRI/2, z0), (x, z0+h)] if up else [(x-TRI/2, z0+h), (x+TRI/2, z0+h), (x, z0)])
            w = t.buffer(-WEB/2, join_style=2).intersection(keep)
            for g in getattr(w, 'geoms', [w]):
                g = g.buffer(-RC, join_style=1, quad_segs=3).buffer(RC, join_style=1, quad_segs=3).simplify(0.1)
                for q in getattr(g, 'geoms', [g]):
                    if q.geom_type == 'Polygon' and q.area > 120: out.append(q)
    return out
def plate(side):
    yi = CY + side*(OUT-T)                     # inner face
    y0, y1 = sorted((yi, yi + side*T))
    pl = cq.Plane(origin=(0, y0, 0), xDir=(1, 0, 0), normal=(0, 1, 0))  # local x = x, local y = -z
    pts = [(x, -z) for x, z in list(outline().exterior.coords)[:-1]]
    s = cq.Workplane(pl).polyline(pts).close().extrude(y1-y0)
    for (x, z), d in holes(side): s = s.cut(cq.Workplane(pl).center(x, -z).circle(d/2).extrude(y1-y0))
    W = None
    for q in cutouts(side):
        w = cq.Workplane(pl).polyline([(x, -z) for x, z in list(q.exterior.coords)[:-1]]).close().extrude(y1-y0).val()
        W = w if W is None else W.fuse(w)
    if W is not None: s = s.cut(cq.Workplane(obj=W))
    return s.val()
ycyl = lambda x, z, r, a, b: cq.Solid.makeCylinder(r, abs(b-a), cq.Vector(x, min(a, b), z), cq.Vector(0, 1, 0))
def standoffs(side):
    yi = CY + side*(OUT-T); S = []
    hx, hz = HUB[side]
    for a, b in corners(side):
            x, z = hx+a, hz+b
            f = HUB_FLANGE[side]; S.append(('M3 stud 22', ycyl(x, z, 1.45, f - side*15.6, f + side*6.4)))   # replaces the M3x14: 6 into the hub standoff, through the 9.6 flange, 6.4 into the cover standoff
            S.append((f'M3 standoff {abs(yi-HUB_FLANGE[side]):.1f}', ycyl(x, z, 2.75, HUB_FLANGE[side], yi).cut(ycyl(x, z, 1.5, -300, 300))))
    S.append((f'M4 standoff {abs(yi-FRAME_OUT[side]):.1f}', ycyl(*FRONT, 3.0, FRAME_OUT[side], yi).cut(ycyl(*FRONT, 2.0, -300, 300))))
    S.append((f'M4 rail standoff {abs(yi-RAIL_OUT[side]):.1f}', ycyl(*RAIL, 3.0, RAIL_OUT[side], yi).cut(ycyl(*RAIL, 2.0, -300, 300))))
    S.append((f'M4 intake standoff {abs(yi-SUP_OUT[side]):.1f}', ycyl(*INTAKE, 3.0, SUP_OUT[side], yi).cut(ycyl(*INTAKE, 2.0, -300, 300))))
    return S
def svg(side, path):
    P = outline(); W = X1-X0; H = ZTOP-ZLOW
    X = (lambda x: X1-x) if side > 0 else (lambda x: x-X0)   # drawn as seen from outside the robot
    ring = lambda c: 'M'+' L'.join(f'{X(x):.3f},{ZTOP-z:.3f}' for x, z in list(c)[:-1])+' Z'
    d = [ring(Point(*c).buffer(r/2, 32).exterior.coords) for c, r in holes(side)] + [ring(q.exterior.coords) for q in cutouts(side)] + [ring(P.exterior.coords)]
    open(path, 'w').write(f'<svg xmlns="http://www.w3.org/2000/svg" width="{W:.3f}mm" height="{H:.3f}mm" viewBox="0 0 {W:.3f} {H:.3f}">\n' + ''.join(f'<path d="{q}" fill="none" stroke="#ff0000" stroke-width="0.1"/>\n' for q in d) + '</svg>\n')
def dxf(side, path):
    import ezdxf
    doc = ezdxf.new(); m = doc.modelspace(); X = (lambda x: X1-x) if side > 0 else (lambda x: x-X0)
    m.add_lwpolyline([(X(x), z-ZLOW) for x, z in outline().exterior.coords], close=True)
    for (x, z), r in holes(side): m.add_circle((X(x), z-ZLOW), r/2)
    for q in cutouts(side): m.add_lwpolyline([(X(x), z-ZLOW) for x, z in q.exterior.coords], close=True)
    doc.saveas(path)
if __name__ == '__main__':
    A = cq.Assembly(name='Side covers')
    for side, n in ((-1, 'left'), (1, 'right')):
        svg(side, f'{HERE}/laser/side-cover-{n}-{T:g}mm.svg'); dxf(side, f'{HERE}/laser/side-cover-{n}-{T:g}mm.dxf')
        A.add(cq.Workplane(obj=plate(side)), name=f'side cover {n}', color=cq.Color(.55, .75, .9))
        for k, (nm, s) in enumerate(standoffs(side)): A.add(cq.Workplane(obj=s), name=f'{nm} {n} {k}', color=cq.Color(.75, .78, .84))
        b = plate(side).BoundingBox(); print(n, [round(v, 1) for v in (b.xmin, b.xmax, b.ymin, b.ymax, b.zmin, b.zmax)], sorted({nm for nm, _ in standoffs(side)}))
    A.export(f'{HERE}/side-covers.step'); print('area cm2', round(outline().area/100, 1), 'after cutouts', round((outline().area - sum(q.area for q in cutouts(1)))/100, 1), 'windows', len(cutouts(1)), len(cutouts(-1)))
