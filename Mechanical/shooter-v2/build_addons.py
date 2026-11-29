# shooter v2 add-ons: side plates, hood sector gear + servo pinion, 5203 chain drive, guide pins.
# Run inside Fusion (via MCP or Scripts and Add-Ins) with the `shooter v2` design active.
# Each build_* call deletes and rebuilds its own components, so it's safe to re-run.
# It never edits Body1 (wheel), Body2 (hood) or Body7 (shaft), except build_shaft_ext, which joins
# an 18 mm extension onto the +x end of Body7.
#
# Frame (matches the model): x = shaft axis, y/z = side view, +z up. Ball enters at the bottom of
# the hood and leaves at the top, heading -y. Hood angle alpha = 0 is where Body2 sits now
# (exit end at polar 72 deg, about 18 deg launch). alpha -45 gives about 63 deg launch.
import adsk.core, adsk.fusion, math

app = adsk.core.Application.get()
design = adsk.fusion.Design.cast(app.activeProduct)
root = design.rootComponent
V = adsk.core.ValueInput
P3 = adsk.core.Point3D
CM = 0.1
D2R = math.pi / 180

# ---------------- key numbers (mm) ----------------
PLATE_T = 6.0
PLATE_MX = (-85.0, -79.0)       # -x plate: 2 mm off the hood's -x fan plate (x -77)
PLATE_PX = (13.0, 19.0)         # +x plate: 2 mm past the sector gear (x 5..11)
BRG_D = 22.0                    # PLACEHOLDER flywheel-shaft bearing bore
M4 = 4.3
PIN_D = 3.0                     # guide pin, press fit in plate, rides in the 3 mm groove
PIN_R, PIN_TH = 122.3, 10.0     # groove centre radius; pin angle (hood-frame 5..55 over travel)

MOD = 2.0                       # gear module
SECTOR_N, PINION_N = 124, 26    # ring sector is part of a 124T gear: ratio 4.77:1
SECTOR_R = MOD * SECTOR_N / 2   # 124, at the hood rim
PINION_R = MOD * PINION_N / 2   # 26
PINION_TH = 14.0                # pinion direction from the shaft, deg
CD = SECTOR_R + PINION_R        # 150: pinion and servo sit outside the hood sweep
PIN_C = (CD * math.cos(PINION_TH * D2R), CD * math.sin(PINION_TH * D2R))  # (145.54, 36.29)
SECTOR_X = (5.0, 11.0)          # bolted to the +x fan plate's outer face
PINION_X = (7.0, 11.0)
SECTOR_K = range(-5, 20)        # 25 teeth at 14 + 2.903k deg: -0.5 .. 69.2 deg
SECTOR_R_IN = 98.0
SECTOR_BOLTS = [(105, 3), (115, 3), (105, 61), (115, 61)]   # (r, deg) hood frame, M4 into heat-set inserts
SECTOR_NAME = f'Hood ring {SECTOR_N}T m{MOD:g}'
PINION_NAME = f'Servo pinion {PINION_N}T m{MOD:g}'

CHAIN_P, SPROCKET_N, LINKS = 6.35, 16, 54          # #25 placeholder: confirm goBILDA's pitch
CHAIN_C = (LINKS - SPROCKET_N) * CHAIN_P / 2        # 120.65
SPROCKET_PD = CHAIN_P / math.sin(math.pi / SPROCKET_N)
SPROCKET_OD = CHAIN_P * (0.6 + 1 / math.tan(math.pi / SPROCKET_N))
MOTOR_TH = 225.0
MOTOR_C = (CHAIN_C * math.cos(MOTOR_TH * D2R), CHAIN_C * math.sin(MOTOR_TH * D2R))
MOTOR_D, MOTOR_LEN = 36.0, 90.0                     # PLACEHOLDER 5203 1:1 body
CHAIN_X = (-92.0, -89.0)                            # sprocket plane, outboard of the -x plate

STANDOFFS = [(-40.0, -80.0), (-120.0, 40.0), (160.0, -55.0)]
HEX_AF = 12.0                   # 12 mm hex M5 standoffs, cut to length
HEX_AC = HEX_AF * 2 / math.sqrt(3)   # 13.86 across corners
M5 = 5.3
OUTLINE = [(-135, -125), (175, -125), (175, 75), (110, 75), (60, 50), (15, 30), (-110, 58), (-135, 58)]
MOUNT_Z = -117.0
MOUNT_Y = [-120 + 24 * i for i in range(13)]        # 24 mm = 3 x goBILDA 8 mm grid

# servo 2000-0025-0003, PLACEHOLDER sizes: body 40 x 20 x 38.5, spline 10 mm from the +z end.
# Inside the plates: spline points +x into the gear plane, body runs -x from its top face.
SERVO_TOP_X = 6.0               # body x -32.5..6, spline x 6..10
SERVO_TAB_X = (-6.5, -4.0)      # tabs sit on the -x face of the bracket wall
SERVO_BODY = (PIN_C[0] - 10, PIN_C[0] + 10, PIN_C[1] - 30, PIN_C[1] + 10)
SERVO_HOLES = [(PIN_C[0] + dy, PIN_C[1] - 10 + dz) for dy in (-5, 5) for dz in (-24.75, 24.75)]
# servo cartridge bracket: wall x -4..2, 4 legs x 2..13 screwed through the +x plate
BRACKET_WALL_X = (-4.0, 2.0)
BRACKET_LEGS = [(130.34, 68.19), (160.74, 68.19), (136.04, -8.01), (155.04, -8.01)]
BRACKET_U = (math.cos(PINION_TH * D2R), math.sin(PINION_TH * D2R))   # slot direction = line of centres
INSERT_D = 5.6                  # M4 heat-set insert pocket


# ---------------- helpers ----------------
def get_comp(name):
    for occ in list(root.occurrences):
        if occ.component.name == name:
            occ.deleteMe()
    occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    occ.component.name = name
    return occ.component


def sketch_at(comp, x):
    pi = comp.constructionPlanes.createInput()
    pi.setByOffset(comp.yZConstructionPlane, V.createByReal(x * CM))
    pl = comp.constructionPlanes.add(pi)
    pl.isLightBulbOn = False
    sk = comp.sketches.add(pl)
    sk.isComputeDeferred = True
    return sk, x


def spt(s, y, z):
    sk, x = s
    return sk.modelToSketchSpace(P3.create(x * CM, y * CM, z * CM))


def poly(s, pts):
    lines = s[0].sketchCurves.sketchLines
    q = [spt(s, *p) for p in pts]
    first = lines.addByTwoPoints(q[0], q[1])
    prev = first.endSketchPoint
    for p in q[2:]:
        prev = lines.addByTwoPoints(prev, p).endSketchPoint
    lines.addByTwoPoints(prev, first.startSketchPoint)


def circle(s, y, z, d):
    s[0].sketchCurves.sketchCircles.addByCenterRadius(spt(s, y, z), d / 2 * CM)


def arc_pts(cy, cz, r, a0, a1, n):
    return [(cy + r * math.cos(a0 + (a1 - a0) * i / n), cz + r * math.sin(a0 + (a1 - a0) * i / n)) for i in range(n + 1)]


def slot(s, c, u, half, d, n=10):
    # obround of width d, centre c, running +-half along unit vector u
    ang = math.atan2(u[1], u[0])
    a = (c[0] + u[0] * half, c[1] + u[1] * half)
    b = (c[0] - u[0] * half, c[1] - u[1] * half)
    pts = arc_pts(a[0], a[1], d / 2, ang - math.pi / 2, ang + math.pi / 2, n)
    pts += arc_pts(b[0], b[1], d / 2, ang + math.pi / 2, ang + 3 * math.pi / 2, n)
    poly(s, pts)


def extrude(comp, s, dist, pick='max', name=None):
    sk, x = s
    sk.isComputeDeferred = False
    profs = [sk.profiles.item(i) for i in range(sk.profiles.count)]
    if pick == 'max':
        sel = [max(profs, key=lambda p: p.areaProperties().area)]
    elif pick == 'all':
        sel = profs
    else:
        sel = [p for p in profs if pick(p)]
    n = sk.xDirection.crossProduct(sk.yDirection)
    sign = 1 if n.x > 0 else -1
    coll = adsk.core.ObjectCollection.create()
    for p in sel:
        coll.add(p)
    if isinstance(dist, str):
        val = V.createByString(dist if sign > 0 else '-(' + dist + ')')
    else:
        val = V.createByReal(sign * dist * CM)
    ext = comp.features.extrudeFeatures.addSimple(coll, val, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    b = ext.bodies.item(0)
    if name:
        b.name = name
    return b


def hex_post(comp, y, z, x0, x1, name, af=None, rot=0.0):
    # 12 mm A/F hex standoff from x0 to x1, M5 bore shown as a Ø5.3 hole
    rc = (af or HEX_AF) / math.sqrt(3)
    s = sketch_at(comp, x0)
    poly(s, [(y + rc * math.cos(rot + k * math.pi / 3), z + rc * math.sin(rot + k * math.pi / 3)) for k in range(6)])
    circle(s, y, z, M5)
    return extrude(comp, s, x1 - x0, name=name)


def cyl(comp, y, z, x0, x1, d, name):
    s = sketch_at(comp, x0)
    circle(s, y, z, d)
    return extrude(comp, s, x1 - x0, name=name)


def set_param(name, mm, comment):
    p = design.userParameters.itemByName(name)
    if p:
        p.expression = f'{mm} mm'
    else:
        design.userParameters.add(name, V.createByString(f'{mm} mm'), 'mm', comment)


# ---------------- involute gears ----------------
def inv(a):
    return math.tan(a) - a


def gear_pts(cy, cz, R, N, centres, rf_extra=None, back=0.15, nfl=8):
    """Outline points (CCW) for teeth centred at angles `centres` (rad) on a gear of pitch radius R."""
    a0 = 20 * D2R
    rb = R * math.cos(a0)
    ra, rf = R + MOD, R - 1.25 * MOD

    def psi(r):
        ar = math.acos(rb / max(r, rb))
        return math.pi / (2 * N) + inv(a0) - inv(ar) - back / (2 * r)

    r0 = max(rf, rb)
    up = ([rf] if rf < rb else []) + [r0 + (ra - r0) * i / nfl for i in range(nfl + 1)]
    P = lambda r, t: (cy + r * math.cos(t), cz + r * math.sin(t))
    pts = []
    for k, tc in enumerate(centres):
        pts += [P(r, tc - psi(r)) for r in up]
        pts += [P(ra, tc - psi(ra) + 2 * psi(ra) * i / 3) for i in range(1, 3)]
        pts += [P(r, tc + psi(r)) for r in reversed(up)]
        if k + 1 < len(centres):
            a, b = tc + psi(rf), centres[k + 1] - psi(rf)
            pts += [P(rf, a + (b - a) * i / 3) for i in range(1, 3)]
    return pts, rf, psi(rf)


# ---------------- builders ----------------
def build_params():
    set_param('side_plate_t', PLATE_T, 'Shooter side plate thickness')
    set_param('hood_gear_t', SECTOR_X[1] - SECTOR_X[0], 'Hood sector gear thickness')
    print('params ok')


def build_shaft_ext():
    body7 = body_anywhere('Body7')
    # skip if already extended
    if body7.boundingBox.maxPoint.x * 10 > 6:
        print('shaft already extended to x', round(body7.boundingBox.maxPoint.x * 10, 1))
        return
    s = sketch_at(root, 5.0)
    circle(s, 0, 0, 8.0)
    sk = s[0]
    sk.isComputeDeferred = False
    sk.name = 'ShaftExt'
    prof = sk.profiles.item(0)
    n = sk.xDirection.crossProduct(sk.yDirection)
    ei = root.features.extrudeFeatures.createInput(prof, adsk.fusion.FeatureOperations.JoinFeatureOperation)
    ei.setDistanceExtent(False, V.createByReal((1 if n.x > 0 else -1) * 18 * CM))
    ei.participantBodies = [body7]
    root.features.extrudeFeatures.add(ei)
    print('shaft now to x', round(body7.boundingBox.maxPoint.x * 10, 1))


def _plate(comp, xs, name, extra, pin=True):
    s = sketch_at(comp, xs[0])
    s[0].name = name
    poly(s, OUTLINE)
    circle(s, 0, 0, BRG_D)
    if pin:
        circle(s, PIN_R * math.cos(PIN_TH * D2R), PIN_R * math.sin(PIN_TH * D2R), PIN_D)
    for y, z in STANDOFFS:
        circle(s, y, z, M5)
    for y in MOUNT_Y:
        circle(s, y, MOUNT_Z, M4)
    extra(s)
    return extrude(comp, s, 'side_plate_t', name=name)


def build_plates():
    comp = get_comp('Side Plates')
    u = (-MOTOR_C[0] / CHAIN_C, -MOTOR_C[1] / CHAIN_C)   # motor -> shaft, tension direction

    def motor_holes(s):
        slot(s, MOTOR_C, u, 3.0, 18.0)                   # PLACEHOLDER face boss clearance
        for dy in (-8, 8):
            for dz in (-8, 8):                           # PLACEHOLDER 16 mm square M4 pattern
                slot(s, (MOTOR_C[0] + dy, MOTOR_C[1] + dz), u, 3.0, M4)

    def cartridge_holes(s):
        # 4 leg screws in slots along the line of centres: -0.2..+0.5 mm sets the gear backlash
        for (ly, lz) in BRACKET_LEGS:
            c = (ly + 0.15 * BRACKET_U[0], lz + 0.15 * BRACKET_U[1])
            slot(s, c, BRACKET_U, 0.35, M4)
        circle(s, PIN_C[0], PIN_C[1], 14.0)            # access to the pinion's M3 screw

    a = _plate(comp, PLATE_MX, 'Side plate -x (chain)', motor_holes)
    b = _plate(comp, PLATE_PX, 'Side plate +x (servo)', cartridge_holes, pin=False)
    for bd in (a, b):
        bb = bd.boundingBox
        print(bd.name, 'x', round(bb.minPoint.x * 10, 1), round(bb.maxPoint.x * 10, 1), 'vol cm3', round(bd.volume, 1))


def remove_comp(name):
    for occ in list(root.occurrences):
        if occ.component.name == name:
            occ.deleteMe()


def build_gears():
    remove_comp('Hood Gear')                     # old single component
    comp = get_comp('Hood Ring Gear')
    # sector, in the alpha = 0 hood frame
    centres = [(PINION_TH + 360.0 / SECTOR_N * k) * D2R for k in SECTOR_K]
    pts, rf, prf = gear_pts(0, 0, SECTOR_R, SECTOR_N, centres)
    half = math.pi / SECTOR_N
    t0, t1 = centres[0] - half, centres[-1] + half
    r_in = SECTOR_R_IN
    outline = [(r_in * math.cos(t0), r_in * math.sin(t0)), (rf * math.cos(t0), rf * math.sin(t0))]
    outline += pts
    outline += [(rf * math.cos(t1), rf * math.sin(t1))]
    outline += arc_pts(0, 0, r_in, t1, t0, 24)[:-1]
    s = sketch_at(comp, SECTOR_X[0])
    s[0].name = 'Ring sector'
    poly(s, outline)
    for r, th in SECTOR_BOLTS:
        circle(s, r * math.cos(th * D2R), r * math.sin(th * D2R), M4)
    sec = extrude(comp, s, 'hood_gear_t', name=SECTOR_NAME)
    # pinion: gap faces the shaft (PINION_TH + 180), teeth offset by half a pitch
    cy, cz = PIN_C
    comp = get_comp('Servo Pinion')
    pc = [(PINION_TH + 180 + 180.0 / PINION_N + 360.0 / PINION_N * k) * D2R for k in range(PINION_N)]
    ppts, _, _ = gear_pts(cy, cz, PINION_R, PINION_N, pc)
    s2 = sketch_at(comp, PINION_X[0])
    s2[0].name = 'Pinion'
    poly(s2, ppts)
    circle(s2, cy, cz, 6.0)                      # PLACEHOLDER: match the servo hub
    pin = extrude(comp, s2, PINION_X[1] - PINION_X[0], name=PINION_NAME)
    for bd in (sec, pin):
        print(bd.name, 'vol cm3', round(bd.volume, 2), 'faces', bd.faces.count)


def build_drive():
    remove_comp('Flywheel Drive (5203 + chain)')   # old single component
    my, mz = MOTOR_C
    comp = get_comp('Motor 5203 (placeholder)')
    cyl(comp, my, mz, PLATE_MX[1], PLATE_MX[1] + MOTOR_LEN, MOTOR_D, '5203 1:1 body (placeholder)')
    comp = get_comp('Motor Rotor')
    cyl(comp, my, mz, -103.0, PLATE_MX[1], 8.0, '5203 shaft')
    # sprocket bores are cut so the rotor and flywheel joints can find a circular edge on the axis
    sp = sketch_at(comp, CHAIN_X[0])
    circle(sp, my, mz, SPROCKET_OD)
    circle(sp, my, mz, 8.0)
    extrude(comp, sp, CHAIN_X[1] - CHAIN_X[0], name=f'Sprocket {SPROCKET_N}T motor')
    comp = get_comp('Flywheel Sprocket')
    sp = sketch_at(comp, CHAIN_X[0])
    circle(sp, 0, 0, SPROCKET_OD)
    circle(sp, 0, 0, 8.0)
    extrude(comp, sp, CHAIN_X[1] - CHAIN_X[0], name=f'Sprocket {SPROCKET_N}T flywheel')
    comp = get_comp('Chain')
    # chain envelope: racetrack band on the pitch line, 7 mm deep, 5 mm wide
    ang = math.atan2(mz, my)       # shaft -> motor
    r = SPROCKET_PD / 2

    def track(rr):
        # far side of the motor sprocket, then far side of the flywheel sprocket
        pts = arc_pts(my, mz, rr, ang - math.pi / 2, ang + math.pi / 2, 24)
        pts += arc_pts(0, 0, rr, ang + math.pi / 2, ang + 3 * math.pi / 2, 24)
        return pts

    s = sketch_at(comp, -92.5)
    s[0].name = 'Chain'
    poly(s, track(r + 3.5))
    poly(s, track(r - 3.5))
    extrude(comp, s, 5.0, pick=lambda p: p.profileLoops.count == 2, name=f'Chain {LINKS} links (envelope)')
    print('motor at', [round(v, 2) for v in MOTOR_C], 'C', round(CHAIN_C, 2), 'PD', round(SPROCKET_PD, 2))


def build_servo():
    comp = get_comp('Hood Servo 2000-0025-0003 (placeholder)')
    y0, y1, z0, z1 = SERVO_BODY
    s = sketch_at(comp, SERVO_TOP_X - 38.5)
    poly(s, [(y0, z0), (y1, z0), (y1, z1), (y0, z1)])
    extrude(comp, s, 38.5, name='Servo body')
    s = sketch_at(comp, SERVO_TAB_X[0])
    poly(s, [(y0, z0 - 7.25), (y1, z0 - 7.25), (y1, z1 + 7.25), (y0, z1 + 7.25)])
    for h in SERVO_HOLES:
        circle(s, h[0], h[1], M4)
    extrude(comp, s, SERVO_TAB_X[1] - SERVO_TAB_X[0], name='Servo tabs')
    cyl(comp, PIN_C[0], PIN_C[1], SERVO_TOP_X, SERVO_TOP_X + 4.0, 6.0, 'Servo spline (hub fit)')
    print('servo ok')


def _hull(points):
    pts = sorted(set(points))
    cross = lambda o, a, b: (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, hi = [], []
    for p in pts:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], p) <= 0:
            lo.pop()
        lo.append(p)
    for p in reversed(pts):
        while len(hi) >= 2 and cross(hi[-2], hi[-1], p) <= 0:
            hi.pop()
        hi.append(p)
    return lo[:-1] + hi[:-1]


def build_bracket():
    # printed servo cartridge: wall the servo drops into, 4 legs screwed through the +x plate
    comp = get_comp('Servo Cartridge Bracket')
    ring = []
    for ly, lz in BRACKET_LEGS:
        ring += [(round(ly + 5.5 * math.cos(k * math.pi / 18), 4), round(lz + 5.5 * math.sin(k * math.pi / 18), 4)) for k in range(36)]
    s = sketch_at(comp, BRACKET_WALL_X[0])
    s[0].name = 'Bracket wall'
    poly(s, _hull(ring))
    y0, y1, z0, z1 = SERVO_BODY
    poly(s, [(y0 - 0.3, z0 - 0.3), (y1 + 0.3, z0 - 0.3), (y1 + 0.3, z1 + 0.3), (y0 - 0.3, z1 + 0.3)])
    for h in SERVO_HOLES:
        circle(s, h[0], h[1], INSERT_D)             # M4 heat-set inserts for the tab screws
    wall = extrude(comp, s, BRACKET_WALL_X[1] - BRACKET_WALL_X[0], name='Servo cartridge bracket')
    legs = adsk.core.ObjectCollection.create()
    for i, (ly, lz) in enumerate(BRACKET_LEGS):
        s = sketch_at(comp, BRACKET_WALL_X[1])
        circle(s, ly, lz, 10.0)
        circle(s, ly, lz, INSERT_D)                 # M4 insert, screw from outside the +x plate
        legs.add(extrude(comp, s, PLATE_PX[0] - BRACKET_WALL_X[1], name=f'leg {i + 1}'))
    ci = comp.features.combineFeatures.createInput(wall, legs)
    ci.operation = adsk.fusion.FeatureOperations.JoinFeatureOperation
    comp.features.combineFeatures.add(ci)
    bb = wall.boundingBox
    print(wall.name, 'vol cm3', round(wall.volume, 2), 'x', round(bb.minPoint.x * 10, 1), round(bb.maxPoint.x * 10, 1),
          'y', round(bb.minPoint.y * 10, 1), round(bb.maxPoint.y * 10, 1), 'z', round(bb.minPoint.z * 10, 1), round(bb.maxPoint.z * 10, 1))


def build_hardware():
    comp = get_comp('Standoffs + Guide Pins')
    for i, (y, z) in enumerate(STANDOFFS):
        hex_post(comp, y, z, PLATE_MX[1], PLATE_PX[0], f'Standoff {i + 1} (12 hex M5, {PLATE_PX[0] - PLATE_MX[1]:.0f} mm)')
    py, pz = PIN_R * math.cos(PIN_TH * D2R), PIN_R * math.sin(PIN_TH * D2R)
    cyl(comp, py, pz, PLATE_MX[0], -75.0, PIN_D, 'Guide pin -x (dowel 3x10)')
    # no +x pin: the ring gear covers the +x groove
    print('hardware ok')


# ---------------- squeeze liner ----------------
BALL_D = 71.1
WHEEL_R = 48.0
SQUEEZE = 3.0                          # mm of ball squeeze; reprint the shim to tune (3 / 4.5 / 6)
SHIM_R_OUT = 120.0                     # hood liner's inner surface
SHIM_R_IN = WHEEL_R + BALL_D - SQUEEZE # 116.1
SHIM_TH = (-2.0, 71.6)                 # liner span, hood frame (alpha = 0)
SHIM_LEAD = 12.0                       # deg of lead-in ramp at the entry (bottom) end
SHIM_X = (-64.5, -7.5)                 # slots between the hood's 7 mm liner ribs (x -65 / -7), 0.5 mm each side
BALL_PATH_R = (WHEEL_R + SHIM_R_IN) / 2


def build_shim():
    comp = get_comp('Hood Squeeze Liner')
    a0, a1 = SHIM_TH[0] * D2R, SHIM_TH[1] * D2R
    lead = SHIM_LEAD * D2R
    r_entry = SHIM_R_OUT - 0.6          # 0.6 mm feather edge at the entry so it prints
    inner = []
    n = 40
    for i in range(n + 1):
        t = a0 + (a1 - a0) * i / n
        if t - a0 < lead:
            f = (t - a0) / lead
            f = f * f * (3 - 2 * f)     # smooth ramp
            r = r_entry + (SHIM_R_IN - r_entry) * f
        else:
            r = SHIM_R_IN
        inner.append((r * math.cos(t), r * math.sin(t)))
    outer = arc_pts(0, 0, SHIM_R_OUT, a1, a0, n)
    s = sketch_at(comp, SHIM_X[0])
    s[0].name = 'Squeeze liner'
    poly(s, inner + outer)
    set_param('hood_squeeze', SQUEEZE, 'Ball squeeze set by the hood liner shim')
    b = extrude(comp, s, SHIM_X[1] - SHIM_X[0], name=f'Squeeze liner ({SQUEEZE} mm squeeze)')
    print(b.name, 'vol cm3', round(b.volume, 2), 'gap', round(SHIM_R_IN - WHEEL_R, 1))


# ---------------- check ----------------
def check(alphas=(-45, -40, -30, -20, -10, 0, 5)):
    tbm = adsk.fusion.TemporaryBRepManager.get()
    allb = []
    for b in root.bRepBodies:
        allb.append(b)
    for occ in root.occurrences:
        for b in occ.bRepBodies:
            allb.append(b)
    by = {b.name: b for b in allb}
    moving = [by['Body2']] + [b for b in allb if b.name.startswith(('Hood ring', 'Hood sector', 'Squeeze liner'))]
    fixed = [b for b in allb if b not in moving and b.name not in ('Body1', 'Body7')]
    spinning = [by['Body1'], by['Body7']]

    def hit(a, b):
        ta, tb = tbm.copy(a), tbm.copy(b)
        tbm.booleanOperation(ta, tb, adsk.fusion.BooleanTypes.IntersectionBooleanType)
        return ta.volume * 1000 if ta else 0  # mm3

    out = []
    # static vs static (incl. wheel and shaft)
    stat = fixed + spinning
    for i in range(len(stat)):
        for j in range(i + 1, len(stat)):
            a, b = stat[i], stat[j]
            v = hit(a, b)
            if v > 0.01:
                out.append(f'STATIC {a.name} x {b.name}: {v:.2f} mm3')
    for al in alphas:
        m = adsk.core.Matrix3D.create()
        m.setToRotation(al * D2R, adsk.core.Vector3D.create(1, 0, 0), P3.create(0, 0, 0))
        for mv in moving:
            t = tbm.copy(mv)
            tbm.transform(t, m)
            for f in fixed + spinning:
                if mv.name.startswith(('Hood ring', 'Hood sector')) and f.name.startswith('Servo pinion') and al != 0:
                    continue   # pinion turns with the sector; only check the meshed pose
                tf = tbm.copy(f)
                tt = tbm.copy(t)
                tbm.booleanOperation(tt, tf, adsk.fusion.BooleanTypes.IntersectionBooleanType)
                v = tt.volume * 1000 if tt else 0
                if v > 0.01:
                    out.append(f'alpha {al}: {mv.name} x {f.name}: {v:.2f} mm3')
    print('\n'.join(out) if out else 'no clashes')


# ---------------- motion: components, joints, links ----------------
GROUNDED = ['Side Plates', 'Standoffs + Guide Pins', 'Servo Cartridge Bracket',
            'Hood Servo 2000-0025-0003 (placeholder)', 'Motor 5203 (placeholder)', 'Chain']
J_FLY, J_HOOD, J_PIN, J_MOT = 'SV2 Flywheel', 'SV2 Hood', 'SV2 Pinion', 'SV2 Motor'
HOOD_LIMITS = (-45.0, 5.0)              # alpha, deg


def occ_by_name(name):
    for o in root.occurrences:
        if o.component.name == name:
            return o
    return None


def body_anywhere(name):
    b = root.bRepBodies.itemByName(name)
    if b:
        return b
    for o in root.occurrences:
        for bb in o.bRepBodies:
            if bb.name == name:
                return bb
    return None


def _to_comp(body_names, comp_name):
    occ = occ_by_name(comp_name)
    if occ:
        return occ
    nb = root.bRepBodies.itemByName(body_names[0]).createComponent()
    nb.parentComponent.name = comp_name
    occ = occ_by_name(comp_name)
    for n in body_names[1:]:
        b = root.bRepBodies.itemByName(n)
        if b:
            b.moveToComponent(occ)
    return occ


def _circ_edge(occ, r, x):
    for b in occ.bRepBodies:                     # proxies, assembly context
        for e in b.edges:
            g = e.geometry
            if isinstance(g, adsk.core.Circle3D) and abs(g.radius * 10 - r) < 0.05 and abs(g.normal.x) > 0.99 \
                    and abs(g.center.x * 10 - x) < 0.05:
                return e
    raise RuntimeError(f'no circular edge r{r} at x{x} in {occ.component.name}')


def _cleanup_motion():
    for coll in (root.motionLinks, root.asBuiltJoints, root.rigidGroups):
        for i in range(coll.count - 1, -1, -1):
            it = coll.item(i)
            if it.name.startswith('SV2'):
                it.deleteMe()


def _revolute(name, occ, ground, edge):
    geo = adsk.fusion.JointGeometry.createByCurve(edge, adsk.fusion.JointKeyPointTypes.CenterKeyPoint)
    ji = root.asBuiltJoints.createInput(occ, ground, geo)
    ji.setAsRevoluteJointMotion(adsk.fusion.JointDirections.ZAxisJointDirection)
    j = root.asBuiltJoints.add(ji)
    j.name = name
    return j


def _rigid(name, occs):
    c = adsk.core.ObjectCollection.create()
    for o in occs:
        c.add(o)
    g = root.rigidGroups.add(c, True)
    g.name = name
    return g


def rot_about_x(occ):
    """Signed rotation (deg) of an occurrence about +x, from its transform."""
    m = occ.transform2
    return math.degrees(math.atan2(m.getCell(2, 1), m.getCell(1, 1)))


def build_motion():
    _cleanup_motion()
    fly = _to_comp(['Body1', 'Body7'], 'Flywheel')
    hood = _to_comp(['Body2'], 'Hood')
    plates = occ_by_name('Side Plates')
    for n in GROUNDED:
        o = occ_by_name(n)
        if o:
            o.isGrounded = True
    _rigid('SV2 flywheel group', [fly, occ_by_name('Flywheel Sprocket')])
    _rigid('SV2 hood group', [hood, occ_by_name('Hood Ring Gear'), occ_by_name('Hood Squeeze Liner')])
    jf = _revolute(J_FLY, fly, plates, _circ_edge(fly, 4.0, 23.0))
    jh = _revolute(J_HOOD, hood, plates, _circ_edge(hood, 12.5, 5.0))
    jp = _revolute(J_PIN, occ_by_name('Servo Pinion'), plates, _circ_edge(occ_by_name('Servo Pinion'), 3.0, PINION_X[0]))
    jm = _revolute(J_MOT, occ_by_name('Motor Rotor'), plates, _circ_edge(occ_by_name('Motor Rotor'), 4.0, -103.0))
    for j in (jf, jh, jp, jm):
        print(j.name, 'ok')


def joint(name):
    return root.asBuiltJoints.itemByName(name)


def set_angle(name, deg):
    joint(name).jointMotion.rotationValue = deg * D2R


def link(name, j1, v1, j2, v2, reversed_):
    for i in range(root.motionLinks.count - 1, -1, -1):
        if root.motionLinks.item(i).name == name:
            root.motionLinks.item(i).deleteMe()
    R = adsk.fusion.JointMotionTypes.RevoluteJointRotateMotionType
    li = root.motionLinks.createInput(joint(j1), joint(j2))
    li.motionOne, li.motionTwo = R, R
    li.valueOne, li.valueTwo = V.createByString(v1), V.createByString(v2)
    li.isReversed = reversed_
    ml = root.motionLinks.add(li)
    ml.name = name
    return ml


# ---------------- colours ----------------
COLORS = {
    'Side Plates': (70, 72, 82),
    'Flywheel': (40, 175, 85),
    'Flywheel Sprocket': (190, 190, 196),
    'Hood': (245, 130, 30),
    'Hood Squeeze Liner': (250, 215, 40),
    'Hood Ring Gear': (40, 110, 230),
    'Servo Pinion': (230, 45, 45),
    'Hood Servo 2000-0025-0003 (placeholder)': (28, 28, 32),
    'Servo Cartridge Bracket': (150, 80, 215),
    'Motor 5203 (placeholder)': (30, 175, 175),
    'Motor Rotor': (190, 190, 196),
    'Chain': (45, 45, 50),
    'Standoffs + Guide Pins': (205, 165, 70),
}
BODY_COLORS = {'Body7': (190, 190, 196)}   # flywheel shaft: steel


def _base_appearance():
    for lib in app.materialLibraries:
        if 'Appearance' not in lib.name:
            continue
        for want in ('Plastic - Matte (Black)', 'Plastic - Glossy (Black)'):
            a = lib.appearances.itemByName(want)
            if a:
                return a
        for i in range(lib.appearances.count):
            a = lib.appearances.item(i)
            if a.name.startswith('Plastic'):
                return a
    raise RuntimeError('no plastic appearance found')


def _appearance(name, rgb):
    a = design.appearances.itemByName(name)
    if not a:
        a = design.appearances.addByCopy(_base_appearance(), name)
    for p in a.appearanceProperties:
        if isinstance(p, adsk.core.ColorProperty) and p.id in ('opaque_albedo', 'generic_diffuse', 'surface_albedo'):
            p.value = adsk.core.Color.create(rgb[0], rgb[1], rgb[2], 255)
    return a


def apply_colors():
    for comp_name, rgb in COLORS.items():
        o = occ_by_name(comp_name)
        if not o:
            print('missing', comp_name)
            continue
        a = _appearance('SV2 ' + comp_name, rgb)
        o.appearance = a
        for b in o.bRepBodies:                    # clear body overrides so the occurrence colour shows
            nb = b.nativeObject or b
            if nb.name in BODY_COLORS:
                nb.appearance = _appearance('SV2 ' + nb.name, BODY_COLORS[nb.name])
    print('colours applied')


def build_links():
    # hood joint value = -alpha, so alpha -45..+5 is joint -5..45
    lim = joint(J_HOOD).jointMotion.rotationLimits
    lim.isMinimumValueEnabled, lim.minimumValue = True, -HOOD_LIMITS[1] * D2R
    lim.isMaximumValueEnabled, lim.maximumValue = True, -HOOD_LIMITS[0] * D2R
    link('SV2 chain 1:1', J_FLY, '360 deg', J_MOT, '360 deg', False)
    link('SV2 hood gear', J_HOOD, f'{PINION_N} deg', J_PIN, f'{SECTOR_N} deg', True)
    print('limits and links ok')


def build_all_motion():
    build_motion()
    build_links()
    apply_colors()
