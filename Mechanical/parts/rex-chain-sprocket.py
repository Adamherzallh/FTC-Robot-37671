"""Printed sprocket: goBILDA 8 mm pitch chain (05B, 5 mm rollers, 3 mm inner width) on 8 mm REX.
Run: python rex-chain-sprocket.py [teeth]   (default 14, same envelope as 3302-4008-0014)
Writes rex-chain-sprocket-<N>T.stl and .step. Tooth form per ISO 606."""
import sys, math, pathlib
import cadquery as cq

# Small sizes (under 12T) have no room for a hub inside the chain: the hub sits past the
# chain's pins on a thin neck, with a 45 deg cone so it prints teeth down without support.

N = int(sys.argv[1]) if len(sys.argv) > 1 else 14
P, ROLLER = 8.0, 5.0
PLATE, LENGTH = 2.7, 10.8        # tooth width (chain is 3.0 inside), overall with hub
BORE_AF, BORE_D = 7.25, 8.25     # same REX fit as rex-hex-sleeve.js
SCREW_D = 3.4                    # M3 set screw on a REX flat, through a plain M3 nut (5.5 AF x 2.4)
NUT_AF, NUT_T = 5.7, 2.7         # nut slot, open at the hub end
SEAT_R = ROLLER / 2 + 0.1        # 0.1 print clearance
R = P / 2 / math.sin(math.pi / N)
OD = min(2*R + 3.9, 2*R + 1.25*P - ROLLER)
PLATE_H, PIN_W = 7.11, 8.6       # 05B side plate height, width over the pins (max)
if N == 7: OD = 22.0
HUB_D = min(26.0, 2*R - PLATE_H - 2.5)   # stays inside the chain's side plates
SMALL = HUB_D < 20
if SMALL:
    HUB_D = 20.0
    NECK_D = min(14.0, 2*(R*math.cos(math.pi/N) - PLATE_H/2) - 0.3)   # 0.15 clear of straight-sided plates
    assert NECK_D >= BORE_D + 0.8, 'too few teeth for an 8 mm REX bore'
    CONE0 = PLATE/2 + PIN_W/2 + 0.4                    # hub starts past the pins
    CONE1 = CONE0 + (HUB_D - NECK_D)/2
    LENGTH = round(CONE1 + 7.0, 1)

def build():
    a = math.radians(180 - (140 - 90/N)/2)            # end of the roller seat
    re = 0.12 * ROLLER * (N + 2)                       # flank radius
    u = (math.cos(a), math.sin(a))
    E = (R + SEAT_R*u[0], SEAT_R*u[1])
    F = (R + (SEAT_R+re)*u[0], (SEAT_R+re)*u[1])
    d, ro = math.hypot(*F), OD/2                       # flank circle meets the tip circle
    base = math.atan2(F[1], F[0])
    g = math.acos((d*d + ro*ro - re*re)/(2*d*ro))
    t = base - g
    half = math.pi/N
    assert 0 < t < half, 'teeth come to a point below OD'
    T = (ro*math.cos(t), ro*math.sin(t))
    a0, a1 = (math.atan2(q[1]-F[1], q[0]-F[0]) for q in (E, T))
    am = a0 + ((a1-a0+math.pi) % (2*math.pi) - math.pi)/2
    M = (F[0]+re*math.cos(am), F[1]+re*math.sin(am))
    rot = lambda p, k: (p[0]*math.cos(2*half*k)-p[1]*math.sin(2*half*k),
                        p[0]*math.sin(2*half*k)+p[1]*math.cos(2*half*k))
    mir = lambda p: (p[0], -p[1])
    w = cq.Workplane('XY').moveTo(*mir(T))
    for k in range(N):
        w = (w.threePointArc(rot(mir(M), k), rot(mir(E), k))
              .threePointArc(rot((R-SEAT_R, 0), k), rot(E, k))
              .threePointArc(rot(M, k), rot(T, k))
              .threePointArc(rot((ro*math.cos(half), ro*math.sin(half)), k), rot(mir(T), k+1)))
    teeth = w.close().extrude(PLATE)
    # bevel both tooth sides so the chain finds its way on (45 deg on the bed side: no droop)
    c = 0.6
    bev = (cq.Workplane('XZ').polyline([(0,0),(ro-c,0),(ro,c),(ro,PLATE-c),(ro-2,PLATE),(0,PLATE)])
           .close().revolve(360, (0,0,0), (0,1,0)))
    if SMALL:
        hub = (cq.Workplane('XZ').polyline([(0,0),(NECK_D/2,0),(NECK_D/2,CONE0),(HUB_D/2,CONE1),
               (HUB_D/2,LENGTH-.5),(HUB_D/2-.5,LENGTH),(0,LENGTH)]).close().revolve(360, (0,0,0), (0,1,0)))
    else:
        hub = cq.Workplane('XY').circle(HUB_D/2).extrude(LENGTH).faces('>Z').edges().chamfer(0.5)
    s = teeth.intersect(bev).union(hub)
    bore = (cq.Workplane('XY').polygon(6, BORE_AF/math.cos(math.pi/6)).extrude(LENGTH)
            .intersect(cq.Workplane('XY').circle(BORE_D/2).extrude(LENGTH)))
    zc = ((CONE1 if SMALL else PLATE) + LENGTH)/2                            # screw square to a flat (flats at 30 deg + 60k)
    screw = (cq.Workplane('YZ').center(0, zc).circle(SCREW_D/2).extrude(HUB_D)
             .rotate((0,0,0), (0,0,1), 30))
    r0 = 5.2 if SMALL else 5.8                             # plastic between the REX flat and the nut
    nut = (cq.Workplane('XY').box(NUT_T, NUT_AF, LENGTH, centered=(False, True, False))
           .translate((r0, 0, zc - NUT_AF/math.sqrt(3) - .1)).rotate((0,0,0), (0,0,1), 30))
    return s.cut(bore).cut(screw).cut(nut)

if __name__ == '__main__':
    s = build()
    b = s.val().BoundingBox()
    print(f'{N}T PD {2*R:.2f} OD {OD:.2f} hub {HUB_D:.1f} solids {s.solids().size()} valid {s.val().isValid()} bbox {b.xlen:.2f} {b.ylen:.2f} {b.zlen:.2f}')
    vol = lambda a, c: sum(x.Volume() for x in a.intersect(c).solids().vals())
    roll = lambda x, y: cq.Workplane('XY').center(x, y).circle(ROLLER/2).extrude(PLATE)
    worst = 0                                          # roller swinging out of its seat about the next roller
    for i in range(13):
        th = math.radians(i*360/N/12)
        q = (R*math.cos(2*math.pi/N), R*math.sin(2*math.pi/N))
        dx, dy = R-q[0], -q[1]
        worst = max(worst, vol(s, roll(q[0]+dx*math.cos(th)-dy*math.sin(th), q[1]+dx*math.sin(th)+dy*math.cos(th))))
    shaft = (cq.Workplane('XY').polygon(6, 7/math.cos(math.pi/6)).extrude(20).intersect(cq.Workplane('XY').circle(4).extrude(20)))
    print('overlap mm3: roller seating/unseating %.4f, REX shaft %.4f' % (worst, vol(s, shaft)))
    # chain wrapped on the sprocket: straight-sided side plates, both faces, out to the pin width
    k = math.pi/N
    z0, z1 = PLATE/2 - PIN_W/2, PLATE/2 + PIN_W/2
    plates = (cq.Workplane('XY').center(R*math.cos(k), 0).slot2D(P + PLATE_H, PLATE_H, 90).extrude(z1-z0).translate((0,0,z0))
              .cut(cq.Workplane('XY').rect(99,99).extrude(3.0).translate((0,0,PLATE/2-1.5))))
    clash = max(vol(s, plates.rotate((0,0,0),(0,0,1), math.degrees(k*(2*i+1)))) for i in range(N))
    print(f'side plate clash {clash:.4f} mm3, hub dia {HUB_D}, length {LENGTH}' + (f', neck dia {NECK_D:.2f}, cone {CONE0:.2f}..{CONE1:.2f}' if SMALL else ''))
    assert s.solids().size() == 1 and worst < 1e-3 and clash < 1e-3
    out = str(pathlib.Path(__file__).with_name(f'rex-chain-sprocket-{N}T'))
    cq.exporters.export(s, out+'.stl', tolerance=0.01, angularTolerance=0.1)
    cq.exporters.export(s, out+'.step')
