"""Outer side covers for the Starter Bot mount. Run: py side_covers.py
Makes laser/side-cover-left-3mm.svg/.dxf, side-cover-right-3mm.svg/.dxf and side-covers.step (covers + standoffs, Transfer frame, mm).
Frame: x rearward, y right(+), z up, robot centre line y = -2, floor z = -35.64."""
import math, os, cadquery as cq, shapely
from shapely.geometry import Polygon, Point
HERE = os.path.dirname(os.path.abspath(__file__))
T = 3.0                         # sheet; material not chosen yet
CY = -2.0                       # robot centre line
OUT = 224.0                     # outer face from centre: wheels reach 226.4..226.7, the 18 in limit is 228.6
X0, X1, ZTOP, ZWHEEL, ZLOW = -275., 80., 170., 75., 0.
WHEEL_GAP = (-185., -36.)       # between front wheel (ends x -190) and rear wheel (starts x -31), 5 mm clear
HUB = {-1: (-104., 93.5), 1: (-80., 93.5)}
HUB_FLANGE = {-1: -128.6, 1: 124.6}   # outer face of the hub corner flanges (y)
FRONT = (-184., 96.)            # new 4.3 hole in each side frame for the front standoff
FRAME_OUT = {-1: -104., 1: 100.}
def outline():
    p = Polygon([(X0,ZWHEEL),(WHEEL_GAP[0],ZWHEEL),(WHEEL_GAP[0],ZLOW),(WHEEL_GAP[1],ZLOW),(WHEEL_GAP[1],ZWHEEL),(X1,ZWHEEL),(X1,ZTOP),(X0,ZTOP)])
    return p.buffer(6, join_style=1).buffer(-6, join_style=1).buffer(-10, join_style=1).buffer(10, join_style=1)   # R6 inside, R10 outside corners
def holes(side):
    hx, hz = HUB[side]
    return [((hx+a, hz+b), 3.4) for a in (-64, 64) for b in (-44, 44)] + [(FRONT, 4.3)]
def plate(side):
    yi = CY + side*(OUT-T)                     # inner face
    y0, y1 = sorted((yi, yi + side*T))
    pl = cq.Plane(origin=(0, y0, 0), xDir=(1, 0, 0), normal=(0, 1, 0))  # local x = x, local y = -z
    pts = [(x, -z) for x, z in list(outline().exterior.coords)[:-1]]
    s = cq.Workplane(pl).polyline(pts).close().extrude(y1-y0)
    for (x, z), d in holes(side): s = s.cut(cq.Workplane(pl).center(x, -z).circle(d/2).extrude(y1-y0))
    return s.val()
ycyl = lambda x, z, r, a, b: cq.Solid.makeCylinder(r, abs(b-a), cq.Vector(x, min(a, b), z), cq.Vector(0, 1, 0))
def standoffs(side):
    yi = CY + side*(OUT-T); S = []
    hx, hz = HUB[side]
    for a in (-64, 64):
        for b in (-44, 44):
            x, z = hx+a, hz+b
            f = HUB_FLANGE[side]; S.append(('M3 stud 22', ycyl(x, z, 1.45, f - side*15.6, f + side*6.4)))   # replaces the M3x14: 6 into the hub standoff, through the 9.6 flange, 6.4 into the cover standoff
            S.append((f'M3 standoff {abs(yi-HUB_FLANGE[side]):.1f}', ycyl(x, z, 2.75, HUB_FLANGE[side], yi).cut(ycyl(x, z, 1.5, -300, 300))))
    S.append((f'M4 standoff {abs(yi-FRAME_OUT[side]):.1f}', ycyl(*FRONT, 3.0, FRAME_OUT[side], yi).cut(ycyl(*FRONT, 2.0, -300, 300))))
    return S
def svg(side, path):
    P = outline(); W = X1-X0; H = ZTOP-ZLOW
    X = (lambda x: X1-x) if side > 0 else (lambda x: x-X0)   # drawn as seen from outside the robot
    ring = lambda c: 'M'+' L'.join(f'{X(x):.3f},{ZTOP-z:.3f}' for x, z in list(c)[:-1])+' Z'
    d = [ring(Point(*c).buffer(r/2, 32).exterior.coords) for c, r in holes(side)] + [ring(P.exterior.coords)]
    open(path, 'w').write(f'<svg xmlns="http://www.w3.org/2000/svg" width="{W:.3f}mm" height="{H:.3f}mm" viewBox="0 0 {W:.3f} {H:.3f}">\n' + ''.join(f'<path d="{q}" fill="none" stroke="#ff0000" stroke-width="0.1"/>\n' for q in d) + '</svg>\n')
def dxf(side, path):
    import ezdxf
    doc = ezdxf.new(); m = doc.modelspace(); X = (lambda x: X1-x) if side > 0 else (lambda x: x-X0)
    m.add_lwpolyline([(X(x), z-ZLOW) for x, z in outline().exterior.coords], close=True)
    for (x, z), r in holes(side): m.add_circle((X(x), z-ZLOW), r/2)
    doc.saveas(path)
if __name__ == '__main__':
    A = cq.Assembly(name='Side covers')
    for side, n in ((-1, 'left'), (1, 'right')):
        svg(side, f'{HERE}/laser/side-cover-{n}-{T:g}mm.svg'); dxf(side, f'{HERE}/laser/side-cover-{n}-{T:g}mm.dxf')
        A.add(cq.Workplane(obj=plate(side)), name=f'side cover {n}', color=cq.Color(.55, .75, .9))
        for k, (nm, s) in enumerate(standoffs(side)): A.add(cq.Workplane(obj=s), name=f'{nm} {n} {k}', color=cq.Color(.75, .78, .84))
        b = plate(side).BoundingBox(); print(n, [round(v, 1) for v in (b.xmin, b.xmax, b.ymin, b.ymax, b.zmin, b.zmax)], sorted({nm for nm, _ in standoffs(side)}))
    A.export(f'{HERE}/side-covers.step'); print('area cm2', round(outline().area/100, 1))
