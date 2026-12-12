"""Our intake (as built, measured from photos 2026-12-12). Run: py team_intake.py -> team-intake.step
Frame (same as the Fusion design / Transfer frame): x rearward (front is -x), y right(+), z up, floor z -35.64, centre line y -2.
Everything except the two servos and their blocks pivots on the servo axis (x -318, z 88, along y).
Sizes come from photos with a rule: about +-2 mm on wheel sizes, +-20 mm on absolute x and z. See README.md."""
import os, cadquery as cq
HERE = os.path.dirname(os.path.abspath(__file__))
SX, SZ = -312.0, 31.4            # roller shaft axis
MX, MZ = -337.5, 82.0            # motor axis
PX, PZ = -318.0, 88.0            # servo / pivot axis

def ycyl(x, z, r, y0, y1):
    return cq.Workplane(obj=cq.Solid.makeCylinder(r, y1 - y0, cq.Vector(x, y0, z), cq.Vector(0, 1, 0)))
def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane().box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))
def channel(xweb, xback, y0, y1, z0, z1, t=2.5):
    """U-channel, web vertical at the front (xweb), flanges pointing back to xback."""
    return box(xweb, xweb + t, y0, y1, z0, z1).union(box(xweb, xback, y0, y1, z0, z0 + t)).union(box(xweb, xback, y0, y1, z1 - t, z1))

PIV, FIX = [], []
P = lambda n, s, c: PIV.append((n, s, c)); F = lambda n, s, c: FIX.append((n, s, c))
BLACK, GREEN, YEL, ALU, GREY, WHITE = (.1, .1, .1), (.35, .8, .25), (.95, .8, .1), (.78, .8, .84), (.45, .45, .48), (.95, .95, .95)

# roller shaft stack (y ranges from the rule)
P('roller shaft 8 mm REX 250', ycyl(SX, SZ, 4, -127, 123), ALU)
for i, (a, b) in enumerate([(95, 116.5), (30, 44), (-43, -28), (-112, -88)]):
    P(f'black wheel 40 {i+1}', ycyl(SX, SZ, 20, a, b).cut(ycyl(SX, SZ, 4, -200, 200)), BLACK)
for n, (a, b) in zip('ABC', [(53.5, 77.5), (-19.5, 4.5), (-86, -62)]):
    P(f'green drum 42 {n}', ycyl(SX, SZ, 21, a, b).cut(ycyl(SX, SZ, 4, -200, 200)), GREEN)
for n, (a, b) in zip('ABC', [(50, 53.5), (-23, -19.5), (-90, -86)]):
    P(f'yellow ring {n}', ycyl(SX, SZ, 8, a, b).cut(ycyl(SX, SZ, 4, -200, 200)), YEL)
P('clamp hub', ycyl(SX, SZ, 9, 77.5, 95).cut(ycyl(SX, SZ, 4, -200, 200)), ALU)
P('collar or bearing', ycyl(SX, SZ, 8, -61, -51).cut(ycyl(SX, SZ, 4, -200, 200)), ALU)
P('roller sprocket 7T', ycyl(SX, SZ, 12.5, 13, 23).cut(ycyl(SX, SZ, 4, -200, 200)), BLACK)
for n, (a, b) in (('right', (117, 125)), ('left', (-127, -119))):
    P(f'bearing plate {n}', box(SX - 14, SX + 14, a, b, SZ - 19, SZ + 19).cut(ycyl(SX, SZ, 7, -200, 200)), BLACK)
# shaft support angles: x stops at the rail front end (x -290), how they fix is not seen
for n, (a, b) in (('right', (125, 133)), ('left', (-132, -124))):
    P(f'support angle {n}', box(-352, -290, a, a + 3, 11.4, 51.4), ALU)
# motor and chain
P('roller motor 5203 (rpm unknown)', ycyl(MX, MZ, 18, -115, -3), GREY)
P('motor output shaft', ycyl(MX, MZ, 4, -3, 20.5), ALU)
P('motor mount', box(MX - 15, MX + 15, -1, 11, MZ - 20, MZ + 20).cut(ycyl(MX, MZ, 7, -200, 200)), ALU)
P('motor sprocket 7T', ycyl(MX, MZ, 12.5, 13, 23).cut(ycyl(MX, MZ, 4, -200, 200)), BLACK)
chain = ycyl(SX, SZ, 13.5, 14.25, 21.75).union(ycyl(MX, MZ, 13.5, 14.25, 21.75))
import math
dx, dz = MX - SX, MZ - SZ; L = math.hypot(dx, dz); nx, nz = -dz / L * 13.5, dx / L * 13.5
pts = [(SX + nx, SZ + nz), (MX + nx, MZ + nz), (MX - nx, MZ - nz), (SX - nx, SZ - nz)]
web = cq.Workplane('XZ', origin=(0, 21.75, 0)).polyline([(x, z) for x, z in pts]).close().extrude(7.5)
chain = chain.union(web).cut(ycyl(SX, SZ, 9.5, 0, 40)).cut(ycyl(MX, MZ, 9.5, 0, 40))
P('chain 8 mm pitch (envelope)', chain, BLACK)
# channels
P('upper channel 384', channel(-358, -334, -194, 190, 57.4, 105.4), ALU)
P('lower channel 240', channel(-363.6, -339.6, -122, 118, 7.4, 55.4), ALU)
for y in (-62, 58):
    P(f'channel spacer {y}', cq.Workplane(obj=cq.Solid.makeCylinder(4, 2, cq.Vector(-350, y, 55.4), cq.Vector(0, 0, 1))), ALU)
# side flaps (white curved guards)
for n, (a, b) in (('right', (113, 165)), ('left', (-169, -117))):
    g = box(-331.25, -328.75, a, b, -33, 27)
    g = g.cut(cq.Workplane(obj=cq.Solid.makeCylinder(60, 10, cq.Vector(-335, (a + b) / 2, -33 - 45), cq.Vector(1, 0, 0))))
    P(f'side flap {n}', g, WHITE)
# end plates (48 mm channel-style, flange outward at the bottom), hubs
for n, s, (wy0, wy1), ft in (('right', 1, (194.5, 197), 208), ('left', -1, (-199, -196.5), -212)):
    pl = box(-350, -205, wy0, wy1, 71, 119)
    fl = box(-350, -205, *(sorted((wy1 if s > 0 else wy0, ft))), 71, 73.5)
    P(f'end plate {n}', pl.union(fl), ALU)
    hy = (184, 194) if s > 0 else (-198, -188)
    P(f'servo hub {n}', ycyl(PX, PZ, 16, *hy), ALU)
    # arch leg: outside the plate web, from the bolts forward, then in to the crossbar
    ly = (wy1, wy1 + 4) if s > 0 else (wy0 - 4, wy0)
    P(f'arch leg {n}', box(-420, -205, *ly, 80.5, 105.5), WHITE)
    cy = 168 if s > 0 else -172
    lo, hi = sorted((cy, ly[0] if s > 0 else ly[1]))
    P(f'arch corner {n}', box(-440, -420, lo, hi, 80.5, 105.5).cut(box(-436, -420, lo + (4 if s < 0 else 0), hi - (4 if s > 0 else 0), 80, 106)), WHITE)
P('arch crossbar (2 printed halves)', box(-488, -438, -172, 168, 90, 93).union(box(-488, -485, -172, 168, 90, 105)), WHITE)
# fixed: servos and their blocks
for n, s in (('right', 1), ('left', -1)):
    by = (133, 173) if s > 0 else (-177, -137)
    F(f'servo {n} ' + ('2000 series' if s > 0 else '2000-0025-0002'), box(-328, -288, *by, 78, 98), (.25, .25, .27))
    bl = (173, 184) if s > 0 else (-188, -177)
    F(f'servo blocks {n}', box(-330, -306, *bl, 76, 100).cut(ycyl(PX, PZ, 4, -300, 300)), ALU)

if __name__ == '__main__':
    A = cq.Assembly(name='Team intake')
    a = cq.Assembly(name='Intake pivoting'); b = cq.Assembly(name='Intake servos (fixed)')
    for n, s, c in PIV: a.add(s, name=n, color=cq.Color(*c))
    for n, s, c in FIX: b.add(s, name=n, color=cq.Color(*c))
    A.add(a); A.add(b)
    A.export(f'{HERE}/team-intake.step')
    bb = cq.Compound.makeCompound([s.val() for _, s, _ in PIV + FIX]).BoundingBox()
    print(len(PIV), len(FIX), [round(v, 1) for v in (bb.xmin, bb.xmax, bb.ymin, bb.ymax, bb.zmin, bb.zmax)])
