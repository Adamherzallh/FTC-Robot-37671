"""Our intake, as built. Run: py team_intake.py -> team-intake.step, flower-arch-v2.step
Measured from photos (2026-12-12) and a second video with a rule (IMG_9422, 2026-12-12).
Frame (same as the Fusion design): x rearward (front is -x), y right(+), z up, floor z -35.64, centre line y -2.
FIXED: roller, wheels, drums, chain, motor, upper and lower channels, side flaps, servos.
SWINGS (servo axis x -294, z 90, along y): the two 144 mm goBILDA 1121 channels on the servo hubs, the white arch on them.
Arm frame: f = forward when stowed (upright), u = up from the pivot. Stowed (0 deg): x = PX - f, z = PZ + u.
Accuracy: about +-2 mm on wheel sizes, +-8 mm on the pivot, +-20 mm on other absolute x and z. See README.md."""
import os, math, cadquery as cq
HERE = os.path.dirname(os.path.abspath(__file__))
POLLEN, WR = 71.1, 25.0          # Pollen dia; intake wheels are 50 mm (team, 2026-12-12)
DZ = (-35.64 + POLLEN + WR) - 31.4   # raise the fixed intake so a Pollen just fits under the wheels (+29.1)
SX, SZ = -312.0, 31.4            # roller shaft axis as first measured (raised by DZ at the end)
MX, MZ = -337.5, 82.0            # motor axis (raised by DZ)
PX, PZ = -294.0, 90.0            # servo / arm pivot axis
CY = -2.0                        # robot centre line

def ycyl(x, z, r, y0, y1):
    return cq.Workplane(obj=cq.Solid.makeCylinder(r, y1 - y0, cq.Vector(x, y0, z), cq.Vector(0, 1, 0)))
def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane().box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))
def channel(xweb, xback, y0, y1, z0, z1, t=2.5):
    """U-channel, web vertical at the front (xweb), flanges pointing back to xback."""
    return box(xweb, xweb + t, y0, y1, z0, z1).union(box(xweb, xback, y0, y1, z0, z0 + t)).union(box(xweb, xback, y0, y1, z1 - t, z1))
def fu(pts, y0, y1):
    """Prism from an outline in the arm frame (f, u), between y0 and y1, at the stowed pose."""
    return cq.Workplane('XZ', origin=(0, y1, 0)).polyline([(PX - f, PZ + u) for f, u in pts]).close().extrude(y1 - y0)
def furect(f0, f1, u0, u1, y0, y1):
    return fu([(f0, u0), (f1, u0), (f1, u1), (f0, u1)], y0, y1)
def side_y(s, d0, d1):
    """Distance d0..d1 out from the centre line -> y range on side s (+1 right, -1 left)."""
    return tuple(sorted((CY + s * d0, CY + s * d1)))

FIX, ARM, V2 = [], [], []
F = lambda n, s, c: FIX.append((n, s, c)); A = lambda n, s, c: ARM.append((n, s, c)); V = lambda n, s, c: V2.append((n, s, c))
BLACK, GREEN, YEL, ALU, GREY, WHITE, GOLD = (.1, .1, .1), (.35, .8, .25), (.95, .8, .1), (.78, .8, .84), (.45, .45, .48), (.95, .95, .95), (.85, .68, .2)

# ---------- fixed ----------
F('roller shaft 8 mm REX 250', ycyl(SX, SZ, 4, -127, 123), ALU)
for i, (a, b) in enumerate([(95, 116.5), (30, 44), (-43, -28), (-112, -88)]):
    F(f'black wheel 50 {i+1}', ycyl(SX, SZ, WR, a, b).cut(ycyl(SX, SZ, 4, -200, 200)), BLACK)
for n, (a, b) in zip('ABC', [(53.5, 77.5), (-19.5, 4.5), (-86, -62)]):
    F(f'green drum 52 {n}', ycyl(SX, SZ, 26, a, b).cut(ycyl(SX, SZ, 4, -200, 200)), GREEN)
for n, (a, b) in zip('ABC', [(50, 53.5), (-23, -19.5), (-90, -86)]):
    F(f'yellow ring {n}', ycyl(SX, SZ, 8, a, b).cut(ycyl(SX, SZ, 4, -200, 200)), YEL)
F('clamp hub', ycyl(SX, SZ, 9, 77.5, 95).cut(ycyl(SX, SZ, 4, -200, 200)), ALU)
F('collar or bearing', ycyl(SX, SZ, 8, -61, -51).cut(ycyl(SX, SZ, 4, -200, 200)), ALU)
F('roller sprocket 7T', ycyl(SX, SZ, 12.5, 13, 23).cut(ycyl(SX, SZ, 4, -200, 200)), BLACK)
for n, (a, b) in (('right', (117, 125)), ('left', (-127, -119))):
    F(f'bearing plate {n}', box(SX - 14, SX + 14, a, b, SZ - 19, SZ + 19).cut(ycyl(SX, SZ, 7, -200, 200)), BLACK)
for n, (a, b) in (('right', (125, 133)), ('left', (-132, -124))):      # how they fix is not seen
    F(f'support angle {n}', box(-352, -290, a, a + 3, 11.4, 51.4), ALU)
F('roller motor 5203 (rpm unknown)', ycyl(MX, MZ, 18, -115, -3), GREY)
F('motor output shaft', ycyl(MX, MZ, 4, -3, 20.5), ALU)
F('motor mount', box(MX - 15, MX + 15, -1, 11, MZ - 20, MZ + 20).cut(ycyl(MX, MZ, 7, -200, 200)), ALU)
F('motor sprocket 7T', ycyl(MX, MZ, 12.5, 13, 23).cut(ycyl(MX, MZ, 4, -200, 200)), BLACK)
chain = ycyl(SX, SZ, 13.5, 14.25, 21.75).union(ycyl(MX, MZ, 13.5, 14.25, 21.75))
dx, dz = MX - SX, MZ - SZ; L = math.hypot(dx, dz); nx, nz = -dz / L * 13.5, dx / L * 13.5
pts = [(SX + nx, SZ + nz), (MX + nx, MZ + nz), (MX - nx, MZ - nz), (SX - nx, SZ - nz)]
web = cq.Workplane('XZ', origin=(0, 21.75, 0)).polyline(pts).close().extrude(7.5)
F('chain 8 mm pitch (envelope)', chain.union(web).cut(ycyl(SX, SZ, 9.5, 0, 40)).cut(ycyl(MX, MZ, 9.5, 0, 40)), BLACK)
F('upper channel 384', channel(-358, -334, -194, 190, 57.4, 105.4), ALU)
F('lower channel 240', channel(-363.6, -339.6, -122, 118, 7.4, 55.4), ALU)
for y in (-62, 58):
    F(f'channel spacer {y}', cq.Workplane(obj=cq.Solid.makeCylinder(4, 2, cq.Vector(-350, y, 55.4), cq.Vector(0, 0, 1))), ALU)
for n, (a, b) in (('right', (113, 165)), ('left', (-169, -117))):      # white curved guards
    g = box(-331.25, -328.75, a, b, -33, 27)
    F(f'side flap {n}', g.cut(cq.Workplane(obj=cq.Solid.makeCylinder(60, 10, cq.Vector(-335, (a + b) / 2, -78), cq.Vector(1, 0, 0)))), WHITE)
for n, s in (('right', 1), ('left', -1)):                                # spline 10 mm from the servo's rear end
    F(f'servo {n} 2000 series', box(-324, -284, *((133, 173) if s > 0 else (-177, -137)), 80, 100), (.25, .25, .27))
    F(f'servo blocks {n}', box(-306, -282, *((173, 184) if s > 0 else (-188, -177)), 78, 102).cut(ycyl(PX, PZ, 4, -300, 300)), ALU)

KEEP = ('side flap', 'servo')                                            # these stay where they were; the rest of the fixed intake goes up DZ
FIX[:] = [(n, s if n.startswith(KEEP) else s.translate((0, 0, DZ)), c) for n, s, c in FIX]

# ---------- swinging arms + arch (as built) ----------
LEG = [(-17, 42), (-17, 103), (-15, 110), (-11, 117), (-4, 123), (2, 127), (14, 135), (27, 142), (48, 150), (61, 153), (87, 160),
       (110, 166), (120.14, 168), (120.14, 136), (110, 135), (87, 133), (61, 131), (40, 129), (30, 126), (22, 121), (17, 116),
       (15, 110), (15, 42)]
for n, s in (('right', 1), ('left', -1)):
    web = furect(-24, 24, -28, 116, *side_y(s, 196.5, 199))
    fl = furect(-24, -21.5, -28, 116, *side_y(s, 196.5, 220.5)).union(furect(21.5, 24, -28, 116, *side_y(s, 196.5, 220.5)))
    A(f'arm channel {n} 1121 144 mm', web.union(fl).cut(ycyl(PX, PZ, 7, -300, 300)), ALU)
    A(f'servo hub {n} 32 mm', ycyl(PX, PZ, 16, *side_y(s, 186.5, 196.5)), ALU)
    A(f'arch leg {n}', fu(LEG, *side_y(s, 199, 203)), WHITE)
    A(f'arch end tab {n}', furect(100, 120.14, 136, 168, *side_y(s, 195, 199)), WHITE)
A('arch crossbar (2 printed halves)', furect(120.14, 124.14, 123, 179, -197, 193).union(furect(100, 120.14, 175, 179, -197, 193)), WHITE)
A('gold studs (band)', furect(124.14, 125.64, 139.5, 144.5, 6, 176).union(furect(124.14, 125.64, 139.5, 144.5, -180, -10)), GOLD)

# ---------- flower arch v2 (proposal, replaces the crossbar) ----------
bar = furect(120.14, 124.14, 123, 170, -197, 193)                      # wall trimmed u 179 -> 170 (expansion margin)
bar = bar.union(fu([(120.14, 166), (120.14, 170), (92, 177), (92, 173)], -197, 193))   # rake lip, leans away from the Pollen
for ye, sg in ((193, -1), (-197, 1)):                                   # 30 deg x 20 mm lead-in on each bar end (plan view, deployed)
    tri = [(ye - sg, PZ + 178), (ye + sg * 20, PZ + 178), (ye - sg, PZ + 177 - 12.1)]
    bar = bar.cut(cq.Workplane('YZ', origin=(PX - 135, 0, 0)).polyline(tri).close().extrude(50))
V('flower arch v2 crossbar (proposal)', bar, (.55, .8, 1.0))
for i, y in enumerate(range(-190, 187, 30)):                            # floor skids, dia 6 x 1.5 proud
    V(f'skid {i+1}', cq.Workplane(obj=cq.Solid.makeCylinder(3, 1.5, cq.Vector(PX - 124.14, y, PZ + 142), cq.Vector(-1, 0, 0))), GOLD)

if __name__ == '__main__':
    T = cq.Assembly(name='Team intake')
    a = cq.Assembly(name='Intake arms (swing)'); b = cq.Assembly(name='Intake fixed'); v = cq.Assembly(name='Flower arch v2 (proposal)')
    for n, s, c in ARM: a.add(s, name=n, color=cq.Color(*c))
    for n, s, c in FIX: b.add(s, name=n, color=cq.Color(*c))
    for n, s, c in V2: v.add(s, name=n, color=cq.Color(*c))
    a.add(v); T.add(a); T.add(b)
    T.export(f'{HERE}/team-intake.step')
    v.export(f'{HERE}/flower-arch-v2.step')
    for nm, L_ in (('fixed', FIX), ('arms', ARM), ('v2', V2)):
        bb = cq.Compound.makeCompound([s.val() for _, s, _ in L_]).BoundingBox()
        print(nm, len(L_), [round(q, 1) for q in (bb.xmin, bb.xmax, bb.ymin, bb.ymax, bb.zmin, bb.zmax)])
