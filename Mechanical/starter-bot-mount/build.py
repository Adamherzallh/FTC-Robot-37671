# Shooter + Transfer mounted in the goBILDA 2026-27 mecanum Starter Bot.
# Transfer frame: x rearward, y left(-)/right(+), z up, floor z = -35.64. Run: py build.py
import cadquery as cq, math, os, numpy as np
V = cq.Vector
HERE = os.path.dirname(os.path.abspath(__file__))
I = lambda n: cq.importers.importBrep(f'{HERE}/src/{n}.brep').val()
# ---- change these to match the real robot and hardware ----
INSIDE = 264.0          # between the two long rails
SHEET = 6.0             # side-frame sheet, birch ply. Belts, pulleys and bearings outside the frames sit SHEET-3 further out than at 3 mm
GATE_T = 3.0            # servo gate plate sheet
M4AF, M4T = 7.2, 5.2    # slot for goBILDA M4 locknut, 7 AF x 5
M3AF, M3T = 5.7, 2.7    # slot for plain M3 nut, 5.5 AF x 2.4
WEB = 3.2               # plastic between joint face and M4 nut
# -----------------------------------------------------------
CY = -2.0
YL, YR = CY - INSIDE/2, CY + INSIDE/2          # rail inner faces
RX = -290.4                                    # rail front end; rail holes at RX+8k, z .36 and 32.36
ZLO, ZHI = .36, 32.36
C40, C212, CB = (-189.5, 80.4), (-145.27855, 93.06743), (-103.93403, 113.2325)
C73, C13, CM = (-4.63403, 113.7325), (24.26597, 113.7325), (23.46597, 56.9325)
M9, IN = (-177.4, 127.9), (-235.85, 56.9)
DX, Z0 = -1.93403, 131.1325
BH = [(-162.4, .4), (-130.4, .4), (-162.4, 32.4), (-130.4, 32.4)]
FH = [(-198.4, -21.6), (-198.4, 54.4)]
RH = [(-10.2392, 88.1271), (-29.6277, 50.8821), (-46.9189, 34.7578)]
SH = [(-58.6186, 92.1016), (-78.9340, 69.9312)]
COVER_FRONT = (-184., 96.)                     # front standoff of the outer side cover (side_covers.py)
STAND = [(-90.4,ZLO),(-90.4,ZHI),(-42.4,ZLO),(-26.4,ZHI),(61.6,ZLO),(61.6,ZHI)]
# REV Control or Expansion Hub, outside each frame above the rail: 143 x 103 x 29.5, 4x 3.4 holes at 128 x 88 (REV drawing REV-31-1153-DR)
HUB = {-1: (-104., 93.5), 1: (-80., 93.5)}     # hub centre x, z on the left and right frame
HUBS = 15.0                                    # M3 standoff: clears the Transfer shaft ends and the feed chain
hub_holes = lambda side: [(HUB[side][0]+a, HUB[side][1]+b) for a in (-64, 64) for b in (-44, 44)]
SC = [(-3,-35),(-3,-19),(-3,15),(-3,31),(-42,57.6),(-64,57.6),(-64,-59),(-42,-59)]

box = lambda x0,x1,y0,y1,z0,z1: cq.Solid.makeBox(x1-x0, y1-y0, z1-z0, V(x0,y0,z0))
cyl = lambda p,d,r,h: cq.Solid.makeCylinder(r, h, V(*p), V(*d))
ycyl = lambda x,z,r,y0,y1: cyl((x,y0,z), (0,1,0), r, y1-y0)
def ext(P, y0, y1):
    return cq.Solid.extrudeLinear(cq.Wire.makePolygon([V(x,y0,z) for x,z in P], close=True), [], V(0,y1-y0,0))
def one(s):
    s = sorted(s.Solids(), key=lambda q: -q.Volume()); assert s[0].isValid()
    if len(s) > 1: assert sum(q.Volume() for q in s[1:]) < 60, [q.Volume() for q in s]
    return s[0]
def slot(c, ax, out, L, af, t, back=None):
    """nut slot: c = nut-face point on the screw axis, ax = direction into the part, out = opening direction"""
    ax, out = V(*ax).normalized(), V(*out).normalized()
    pl = cq.Plane(origin=V(*c).toTuple(), xDir=out.toTuple(), normal=ax.toTuple())
    b = af/math.sqrt(3) + .15 if back is None else back
    return cq.Workplane(pl).center((L-b)/2, 0).rect(L+b, af).extrude(t).val()

def mains():
    out = []
    for n, s in (('transfer-main-left', -1), ('transfer-main-right', 1)):
        m = I(n); face = -98. if s < 0 else 94.
        for x, y in SC:
            if y*s < 0: continue
            x += DX
            m = m.fuse(cyl((x,y,Z0-9.5),(0,0,1),2.9,9.5)).cut(cyl((x,y,Z0-9.2),(0,0,1),2.2,10))
            o = {-35:-1, -19:1, 15:-1, 31:1, 57.6:1, -59:-1}[y]
            m = m.cut(slot((x,y,Z0-WEB), (0,0,-1), (0,o,0), 12, M4AF, M4T))
        for x, z in BH:
            m = m.cut(ycyl(x, z, 2.2, *sorted((face+s, face-s*13))))
            up = 1 if z > 20 else -1
            m = m.cut(slot((x,face-s*WEB,z), (0,-s,0), (0,0,up), 30, M4AF, M4T))
        out.append((n, one(m.clean())))
    return out

c20, s20 = math.cos(math.radians(20)), math.sin(math.radians(20))
def rail_holes():
    for yy in (-83.9, 59.5):
        for a in (-16, 0, 64, 96, 120):
            ys, zs = a*c20 - 24*s20, -a*s20 - 24*c20
            yield V(29.55 - ys + DX, yy, 256 + zs + Z0 + 89.6 - 256)
def connector():
    m = I('feed-connector'); n = V(-s20, 0, c20)
    for q in rail_holes():
        o = -1 if q.y < 0 else 1
        m = m.fuse(cq.Solid.makeCylinder(2.9, 8.2, q - n*8.2, n))
        m = m.cut(cq.Solid.makeCylinder(2.2, 12, q - n*11, n))
        m = m.cut(slot((q - n*WEB).toTuple(), (-n).toTuple(), (0,o,0), 15, M4AF, M4T))
    return one(m.clean())

MV = cq.Location(V(-22.378, -2.011, -35.636))
def guide(side):
    """front guide, grown sideways to its rail; also carries the intake shaft bearing"""
    L = side < 0; g = I('front_left' if L else 'front_right').moved(MV)
    Y = lambda d: CY + side*d                  # distance from robot centre
    yb = lambda a, b: sorted((Y(a), Y(b)))
    R = INSIDE/2 - .5
    # wing mid-plane distance from centre, along x
    w = (lambda x: 116.6 + (x+285)*(101.3-116.6)/57) if L else (lambda x: 113.1 + (x+285)*(98.5-113.1)/57)
    def slab(x0, x1, d, z0, z1):               # from inside the wing out to distance d
        P = [(x0, Y(w(x0))), (x1, Y(w(x1))), (x1, Y(d)), (x0, Y(d))]
        return cq.Solid.extrudeLinear(cq.Wire.makePolygon([V(x,y,z0) for x,y in P], close=True), [], V(0,0,z1-z0))
    g = g.fuse(slab(-285, -252.6, R, -30.6, 40.4)).fuse(slab(-254, -226, 116.5, -30.6, 42))
    arm = ext([(-262,30),(-224.5,30),(-224.5,60),(-228.5,67.5),(-243.2,67.5),(-262,44)], *yb(110.5, 116.5))
    g = g.fuse(arm).fuse(slab(-262, -252.6, 116.5, 30, 40.4))
    # bearing 8x14x5 goes in from the rail side, flange stays outside
    g = g.cut(ycyl(*IN, 7.05, *yb(112.4, 117))).cut(ycyl(*IN, 5.5, *yb(110, 117)))
    if L:                                      # 80T belt rubbed the top of the old guide: 1.5 mm clearance round it
        (x0,z0), (x1,z1), r = IN, C40, 11.2; k = math.hypot(x1-x0, z1-z0); n = (-(z1-z0)/k*r, (x1-x0)/k*r)
        g = g.cut(ext([(x0+n[0],z0+n[1]),(x1+n[0],z1+n[1]),(x1-n[0],z1-n[1]),(x0-n[0],z0-n[1])], -97.5, -89.5).intersect(box(-224,-190,-98,-89,70,90)))
    # wheel-axle bearing and hub clearance at the rail
    g = g.cut(ycyl(-242.4, 16.4, 17.5, *yb(R-2, R+3)))
    for x, o in ((-274.4, -1), (-258.4, 1)):
        for z in (ZLO, ZHI):
            g = g.cut(ycyl(x, z, 2.25, *yb(R-13, R+1)))
            g = g.cut(slot((x, Y(R-4), z), (0,-side,0), (o,0,0), 14, M4AF, M4T))
    return one(g.clean())

def frame(side):
    """flat laser-cut side frame"""
    L = side < 0; y0, y1 = (-98-SHEET, -98) if L else (94, 94+SHEET)
    low = [(-202.3,-26),(-112,-26),(-84,-8),(-36.7,-8),(-36.7,12),(16,12),(16,-8),(69.6,-8),(69.6,44),(50,90),(38,124)]
    top = [(-118,124),(-166,106),(-202.3,94)] if L else [(-153.5,124),(-153.5,151),(-201.5,151),(-202.3,94)]
    # ears for the two upper hub screws
    ears = [[(-192,90),(-175.5,145),(-160.5,145),(-136,110)], [(-58,118),(-47.5,145),(-32.5,145),(-27,118)]] if L else \
           [[(-153.5,118),(-153.5,145),(-136.5,145),(-126,118)], [(-34,118),(-23.5,145),(-8.5,145),(2,118)]]
    p = ext(low+top, y0, y1)
    for e in ears: p = p.fuse(ext(e, y0, y1))
    p = cq.Workplane(obj=p.clean()).edges('|Y').fillet(2.5).val()
    h = lambda x,z,d: ycyl(x, z, d/2, y0-1, y1+1)
    for c in (C40, C212, CB, C73, C13): p = p.cut(h(*c, 14.0))
    for c in BH+FH+RH+SH+STAND+[COVER_FRONT]: p = p.cut(h(*c, 4.3))
    if not L: p = p.cut(h(*GATE3, 4.3))
    for c in hub_holes(side): p = p.cut(h(*c, 3.4))
    c = CM if L else M9                        # motor on 1201-0043-0002
    p = p.cut(h(*c, 31.0))                     # motor screw heads sit inside this hole, clear of the pulley
    for a in (-1, 1):
        for b in (-1, 1): p = p.cut(h(c[0]+16*a, c[1]+16*b, 4.3))
    return one(p)

# ---- servo gate: finger through the 20 mm gap between the rear arms ----
GP = (25., 86.)                                # servo axis
GATE_OPEN = 34                                 # degrees, tip swings down
GATE3 = (56., 56.)                             # third standoff, to the right side frame
GS = [(GP[0]+a, z) for a in (-16, 16) for z in (GP[1]-16, GP[1]-40)]   # block 1805-0043-0001, M4
def gate_plate():                              # flat 3 mm, y 38..41, under the right arm standoffs
    import shapely
    from shapely.geometry import Point
    P = shapely.unary_union([Point(*q).buffer(r) for q, r in ((RH[0],7),(RH[1],7),(GATE3,7))] +
        [shapely.box(GP[0]-21.5, GP[1]-45.5, GP[0]+21.5, GP[1]+19)]).convex_hull.simplify(.02)
    p = ext([q for q in P.exterior.coords][:-1], 38, 38+GATE_T)
    for c in (RH[0], RH[1], GATE3, *GS): p = p.cut(ycyl(*c, 2.15, 30, 50))
    return one(p.cut(ycyl(*GP, 7.5, 30, 50)))  # servo block bearing boss
def gate_finger(deg=0):
    import shapely
    from shapely.geometry import LineString
    a = math.radians(-24); tip = (CB[0]+58*math.cos(a), CB[1]+58*math.sin(a))
    F = LineString([GP, (4, 92), (-20, 90), tip]).buffer(4).simplify(.01)
    g = ext([q for q in F.exterior.coords][:-1], -7.5, 3.5)
    g = g.fuse(ycyl(*GP, 7.4, -7.5, 30.4)).fuse(ycyl(*GP, 16, 25.4, 30.4))
    cone = cq.Solid.makeCone(7.4, 11, 3.6, V(GP[0],21.8,GP[1]), V(0,1,0)); g = g.fuse(cone)
    for i in (-8, 8):
        for j in (-8, 8): g = g.cut(ycyl(GP[0]+i, GP[1]+j, 2.15, 20, 31)).cut(ycyl(GP[0]+i, GP[1]+j, 3.8, 20, 25.4))
    g = one(g.clean())
    return g.rotate(V(GP[0],0,GP[1]), V(GP[0],1,GP[1]), -deg) if deg else g

CASE = [(-7.2,38.4),(9.3,81.5),(32.7,21.5),(37.3,132.8),(47.8,71.2),(64.7,114.0)]
JOINT = [(120.45,11.53),(113.36,42.31),(98.54,70.21),(77.02,93.32)]
def holes_x(s, d, xr):                         # exact centres of existing holes
    from OCP.BRepAdaptor import BRepAdaptor_Surface as BAS
    o = {}
    for f in s.Faces():
        if f.geomType() != 'CYLINDER': continue
        c = BAS(f.wrapped).Cylinder()
        if abs(2*c.Radius()-d) < .01 and abs(abs(c.Axis().Direction().X())-1) < 1e-6 and xr[0] < f.BoundingBox().center.x < xr[1]:
            p = c.Axis().Location(); o[round(p.Y(),1), round(p.Z(),1)] = (p.Y(), p.Z())
    return list(o.values())
def hood():
    w, b = I('hood-wall'), I('hood-body')
    cs, js = holes_x(w, 4., (-81,-72)), holes_x(b, 4., (-70,-61)); assert (len(cs), len(js)) == (6, 4), (cs, js)
    xc = lambda y,z,r,x0,x1: cyl((x0,y,z), (1,0,0), r, x1-x0)
    for y, z in cs:                            # nut pressed in from the inner face, M3x25 unchanged
        hexp = cq.Workplane('YZ', origin=(-76.3,0,0)).center(y,z).polygon(6, M3AF/math.cos(math.pi/6)).extrude(8).val()
        w = w.fuse(xc(y,z,2.1,-80.3,-72)).cut(xc(y,z,1.75,-81,-76)).cut(hexp)
    for y, z in js:                            # nut slides in from the outer rim, M3x14 unchanged
        b = b.fuse(xc(y,z,2.1,-69.5,-61.4)).cut(xc(y,z,1.75,-70,-62.5))
        b = b.cut(slot((-66.9,y,z), (1,0,0), (0,y,z), 12, M3AF, M3T))
    return one(w), one(b)

def parts():
    P = dict(mains()); P['feed-connector'] = connector()
    P['front-guide-left'], P['front-guide-right'] = guide(-1), guide(1)
    P['side-frame-left'], P['side-frame-right'] = frame(-1), frame(1)
    P['gate-finger'], P['gate-plate'] = gate_finger(), gate_plate()
    P['hood-wall'], P['hood-body'] = hood()
    return P

def flat(p, side):                             # plate seen from outside the robot -> svg/dxf coordinates (u right, v up)
    return p.rotate(V(0,0,0), V(1,0,0), -90 if side > 0 else 90)
def svg(p, path):
    f = max(p.Faces(), key=lambda q: q.Area()); bb = f.BoundingBox(); W, H = bb.xmax-bb.xmin, bb.zmax-bb.zmin
    mir = p.BoundingBox().ymin > 0             # right plate: look from +y, x runs the other way
    X = (lambda x: bb.xmax-x) if mir else (lambda x: x-bb.xmin)
    d = []
    for w in [f.outerWire()]+f.innerWires():
        pts = []
        for e in w.Edges():
            n = 1 if e.geomType() == 'LINE' else 48
            pts.append([e.positionAt(t/n).toTuple() for t in range(n+1)])
        c = pts.pop(0)
        if pts:
            if min(math.dist(c[0], q) for s in (pts[0][0], pts[0][-1]) for q in [s]) < min(math.dist(c[-1], s) for s in (pts[0][0], pts[0][-1])): c = c[::-1]
        while pts:
            i = min(range(len(pts)), key=lambda i: min(math.dist(c[-1], pts[i][0]), math.dist(c[-1], pts[i][-1]))); s = pts.pop(i)
            if math.dist(c[-1], s[0]) > math.dist(c[-1], s[-1]): s = s[::-1]
            assert math.dist(c[-1], s[0]) < .01; c += s[1:]
        assert math.dist(c[0], c[-1]) < .01
        d.append('M'+' L'.join(f'{X(x):.3f},{bb.zmax-z:.3f}' for x,_,z in c[:-1])+' Z')
    open(path,'w').write(f'<svg xmlns="http://www.w3.org/2000/svg" width="{W:.3f}mm" height="{H:.3f}mm" viewBox="0 0 {W:.3f} {H:.3f}">\n'+''.join(f'<path d="{q}" fill="none" stroke="#ff0000" stroke-width="0.1"/>\n' for q in d[1:]+d[:1])+'</svg>\n')
    return W, H, len(d)-1

if __name__ == '__main__':
    P = parts(); A = cq.Assembly(name='starter-bot-mount')
    LAY = {'transfer-main-left':None,'transfer-main-right':None,'feed-connector':None,'front-guide-left':None,'front-guide-right':None,
           'hood-wall':((0,1,0),-90),'hood-body':((0,1,0),90),'gate-finger':((1,0,0),-90)}
    for n, s in P.items():
        bb = s.BoundingBox(); print(f'{n:22}{bb.xlen:7.1f}{bb.ylen:7.1f}{bb.zlen:7.1f}  {s.Volume()/1000:7.1f} cm3')
        if n[:4] != 'hood': A.add(cq.Workplane(obj=s), name=n)
        s.exportBrep(f'{HERE}/src/out-{n}.brep')
        if 'frame' in n or 'plate' in n: print('   svg', svg(s, f'{HERE}/laser/{n}-{SHEET if 'frame' in n else GATE_T:g}mm.svg'))
        else:
            q = s if LAY[n] is None else s.rotate(V(0,0,0), V(*LAY[n][0]), LAY[n][1]); b = q.BoundingBox()
            q.moved(cq.Location(V(-b.xmin,-b.ymin,-b.zmin))).exportStl(f'{HERE}/print/{n}.stl', .04, .15)
    A.save(f'{HERE}/starter-bot-mount.step')
