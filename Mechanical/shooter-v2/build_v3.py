# shooter v2, V3 layout: real goBILDA sizes, a new hood on bearings, and a full shaft stack where every part touches.
# Loads build_addons.py (helpers, ring gear, servo, cartridge, plates), then overrides its layout numbers.
# Run in Fusion: exec this file, then build_v3(), build_motion_v3(), apply_colors_v3(), and the checks.
#
# Sources (goBILDA drawings/spec sheets, cross-checked; motor and bearing also measured from goBILDA STEP in Strafer V4.1):
#   5203-2402-0001: 107.5 face to encoder back (107.7 with rounding, used here), Ø36, shaft 23.5 past face, M4 on a 16 mm square
#   1611-0514-4008 flanged bearing: 8 mm REX bore, Ø14 body, 5 overall, flange Ø15 x 1
#   1309-0016-4008 sonic hub: Ø32 x 8, REX bore.  3614-0014-0096 Rhino: Ø96 x 32, Ø14 round bore
#   3302-4008-0014 14T clamping sprocket, 8 mm pitch: PD 36, OD 39.9, plate 2.8, 10.8 long with hub
#   goBILDA chain: 8 mm pitch (05B, 3 mm inner width, 5 mm rollers)
import math, adsk.core, adsk.fusion
exec(open(r'C:\Users\Adamh\OneDrive\Desktop\FTC-Robot\Mechanical\shooter-v2\build_addons.py').read(), globals())

# ---------------- layout ----------------
LANE = (-73.0, 5.0)                     # ball lane between the hood plates: Ø71.1 ball, 3.45 mm each side
LANE_C = (LANE[0] + LANE[1]) / 2        # -34
FAN_T = 6.0
FAN_MX = (LANE[0] - FAN_T, LANE[0])     # -79..-73
FAN_PX = (LANE[1], LANE[1] + FAN_T)     # 5..11
HOOD_R_OUT = 122.0                      # fan plates reach the ring gear's tooth root
HOOD_TH = (-2.0, 72.0)                  # hood span at alpha 0 (same as before)
LINER_R_IN = WHEEL_R + BALL_D - SQUEEZE # 116.1: 3 mm squeeze built into the hood
LINER_R_OUT = 120.0
LEAD_DEG = 10.0                         # entry lead-in
RIB_X = [(-55.0, -51.0), (-17.0, -13.0)]
RIB_R = 124.0
HUB_R = 20.0                            # fan plate boss round the bearing (was 14: felt flimsy on the first print)

BRG_OD, BRG_FL_D, BRG_FL_T = 14.0, 15.0, 1.0
BRG_D = BRG_OD                          # side plate bearing bore
HOOD_BORE = 14.1                        # printed bearing seats in the hood (review: Ø14.00 prints tight in PLA)
PLATE_MX = (-88.0, -82.0)
PLATE_PX = (29.0, 35.0)                 # inner gap 111 = motor 107.7 + 3.3
WHEEL_A, WHEEL_B, WHEEL_BORE = (-68.0, -36.0), (-36.0, -4.0), 14.0
HUB_X, HUB_D = (-4.0, 4.0), 32.0
SPACER_D = 10.0                         # clears the bearing outer race
SHAFT_X = (-107.0, 41.0)
# bearings: (x0, x1, flange at x0?)
BRG_SIDE_M = (-89.0, -84.0, True)
BRG_HOOD_M = (-80.0, -75.0, True)
BRG_HOOD_P = (7.0, 12.0, False)
BRG_SIDE_P = (31.0, 36.0, False)
SPACERS = [(-93.0, -89.0), (-84.0, -80.0), (4.0, 7.0), (12.0, 31.0), (36.0, 37.0)]
STEP_SPACER = ((-75.0, -72.0), (-72.0, -68.0), 20.0)   # Ø10 through the fan plate bore, Ø20 face on the wheel
ECLIPS = [(-104.5, -103.8), (37.0, 37.7)]

CHAIN_P, SPROCKET_N, LINKS = 8.0, 14, 44
CHAIN_C = (LINKS - SPROCKET_N) * CHAIN_P / 2            # 120.0
SPROCKET_PD, SPROCKET_OD = 36.0, 39.9
SPR_PLATE = (-95.8, -93.0)              # 2.8 sprocket plate (chain plane), hub outboard
SPR_HUB = (-103.8, -95.8)               # 8 mm clamping hub
SPR_HUB_D = 20.0                        # PLACEHOLDER hub OD
CHAIN_ENV = (-98.4, -90.4)              # 8 mm wide envelope round the 2.8 plate; 2.4 mm off the -x plate
MOTOR_C = (CHAIN_C * math.cos(MOTOR_TH * D2R), CHAIN_C * math.sin(MOTOR_TH * D2R))
MOTOR_D, MOTOR_LEN, MOTOR_SHAFT = 36.0, 107.7, 23.5

SECTOR_X = (FAN_PX[1], FAN_PX[1] + 6.0)  # ring gear 11..17
PINION_X = (13.0, 17.0)
SERVO_TOP_X = 12.0
SERVO_TAB_X = (-0.5, 2.0)
BRACKET_WALL_X = (2.0, 8.0)
PIN_R, PIN_TH = 110.0, 20.0             # -x guide pin; groove 15..65 deg in the hood = hard stops at alpha +5 / -45
GROOVE_W, GROOVE_D = 3.2, 2.5

NEW = adsk.fusion.FeatureOperations.NewBodyFeatureOperation
JOIN = adsk.fusion.FeatureOperations.JoinFeatureOperation
CUT = adsk.fusion.FeatureOperations.CutFeatureOperation


def ext_op(comp, s, dist, op, target=None, pick='max', name=None):
    sk, x = s
    sk.isComputeDeferred = False
    profs = [sk.profiles.item(i) for i in range(sk.profiles.count)]
    sel = [max(profs, key=lambda p: p.areaProperties().area)] if pick == 'max' else [p for p in profs if pick(p)]
    coll = adsk.core.ObjectCollection.create()
    for p in sel:
        coll.add(p)
    n = sk.xDirection.crossProduct(sk.yDirection)
    ei = comp.features.extrudeFeatures.createInput(coll, op)
    ei.setDistanceExtent(False, V.createByReal((1 if n.x > 0 else -1) * dist * CM))
    if target is not None:
        ei.participantBodies = [target]
    f = comp.features.extrudeFeatures.add(ei)
    if op == NEW and name:
        f.bodies.item(0).name = name
    return f.bodies.item(0) if f.bodies.count else None


def ring_body(comp, x0, x1, d_out, d_in, name, y=0.0, z=0.0):
    s = sketch_at(comp, x0)
    circle(s, y, z, d_out)
    if d_in:
        circle(s, y, z, d_in)
        return ext_op(comp, s, x1 - x0, NEW, pick=lambda p: p.profileLoops.count == 2, name=name)
    return ext_op(comp, s, x1 - x0, NEW, name=name)


def add_ring(comp, body, x0, x1, d_out, d_in, y=0.0, z=0.0):
    s = sketch_at(comp, x0)
    circle(s, y, z, d_out)
    circle(s, y, z, d_in)
    ext_op(comp, s, x1 - x0, JOIN, target=body, pick=lambda p: p.profileLoops.count == 2)


def bearing(comp, spec, name):
    x0, x1, flange_at_x0 = spec
    if flange_at_x0:
        b = ring_body(comp, x0, x0 + BRG_FL_T, BRG_FL_D, 8.0, name)
        add_ring(comp, b, x0 + BRG_FL_T, x1, BRG_OD, 8.0)
    else:
        b = ring_body(comp, x0, x1 - BRG_FL_T, BRG_OD, 8.0, name)
        add_ring(comp, b, x1 - BRG_FL_T, x1, BRG_FL_D, 8.0)
    return b


def sprocket(comp, name, y=0.0, z=0.0):
    b = ring_body(comp, SPR_PLATE[0], SPR_PLATE[1], SPROCKET_OD, 8.0, name, y, z)
    add_ring(comp, b, SPR_HUB[0], SPR_HUB[1], SPR_HUB_D, 8.0, y, z)
    return b


def archive_originals():
    """Hide the hand-modelled hood, wheel and shaft and drop the old liner. Originals are kept for reference."""
    for o in list(root.occurrences):
        n = o.component.name
        if (n == 'Hood' and o.component.bRepBodies.itemByName('Body2')) or \
           (n == 'Flywheel' and o.component.bRepBodies.itemByName('Body1')):
            o.isGrounded = False
            o.component.name = 'REF original ' + n.lower()
            o.isLightBulbOn = False
    for n in ('Hood Squeeze Liner', 'Flywheel Sprocket', 'Flywheel Drive (5203 + chain)', 'Motor 5203 (placeholder)', 'Hood Gear'):
        remove_comp(n)
    print('archived:', [o.component.name for o in root.occurrences if o.component.name.startswith('REF')])


def _fan_outline():
    a0, a1 = HOOD_TH[0] * D2R, HOOD_TH[1] * D2R
    pts = arc_pts(0, 0, HUB_R, a1, a0 + 2 * math.pi, 36)          # boss round the shaft, outside the sector
    pts += arc_pts(0, 0, HOOD_R_OUT, a0, a1, 48)
    return pts


def build_hood_v3():
    comp = get_comp('Hood')
    s = sketch_at(comp, FAN_MX[0]); s[0].name = 'Fan plate -x'
    poly(s, _fan_outline()); circle(s, 0, 0, HOOD_BORE)
    hood = ext_op(comp, s, FAN_T, NEW, name='Hood (printed)')
    a0, a1 = HOOD_TH[0] * D2R, HOOD_TH[1] * D2R
    inner = []
    for i in range(61):
        t = a0 + (a1 - a0) * i / 60
        f = min(1.0, (t - a0) / (LEAD_DEG * D2R))
        f = f * f * (3 - 2 * f)
        r = (LINER_R_OUT - 0.6) + (LINER_R_IN - (LINER_R_OUT - 0.6)) * f
        inner.append((r * math.cos(t), r * math.sin(t)))
    s = sketch_at(comp, LANE[0]); s[0].name = 'Liner'
    poly(s, inner + arc_pts(0, 0, LINER_R_OUT, a1, a0, 60))
    ext_op(comp, s, LANE[1] - LANE[0], JOIN, target=hood)
    # +x plate after the liner, so it touches the hood body and fuses to it
    s = sketch_at(comp, FAN_PX[0]); s[0].name = 'Fan plate +x'
    poly(s, _fan_outline()); circle(s, 0, 0, HOOD_BORE)
    ext_op(comp, s, FAN_T, JOIN, target=hood)
    for (x0, x1) in RIB_X:
        s = sketch_at(comp, x0)
        poly(s, arc_pts(0, 0, LINER_R_OUT - 0.5, a0, a1, 48) + arc_pts(0, 0, RIB_R, a1, a0, 48))
        ext_op(comp, s, x1 - x0, JOIN, target=hood)
    g0, g1 = (PIN_TH - HOOD_LIMITS[1]) * D2R, (PIN_TH - HOOD_LIMITS[0]) * D2R
    gpts = arc_pts(0, 0, PIN_R - GROOVE_W / 2, g0, g1, 40)
    gpts += arc_pts(PIN_R * math.cos(g1), PIN_R * math.sin(g1), GROOVE_W / 2, g1 + math.pi, g1, 8)[1:]
    gpts += arc_pts(0, 0, PIN_R + GROOVE_W / 2, g1, g0, 40)[1:]
    gpts += arc_pts(PIN_R * math.cos(g0), PIN_R * math.sin(g0), GROOVE_W / 2, g0, g0 - math.pi, 8)[1:-1]
    s = sketch_at(comp, FAN_MX[0]); s[0].name = 'Guide groove'
    poly(s, gpts)
    ext_op(comp, s, GROOVE_D, CUT, target=hood, pick=lambda p: p.areaProperties().area * 100 < 1000)
    bearing(comp, BRG_HOOD_M, 'Bearing 1611-0514-4008 hood -x')
    bearing(comp, BRG_HOOD_P, 'Bearing 1611-0514-4008 hood +x')
    x = hood.boundingBox
    print('hood vol cm3', round(hood.volume, 1), 'x', round(x.minPoint.x * 10, 1), round(x.maxPoint.x * 10, 1),
          'bodies', [b.name for b in comp.bRepBodies])


def build_flywheel_v3():
    comp = get_comp('Flywheel')
    ring_body(comp, SHAFT_X[0], SHAFT_X[1], 8.0, None, f'Shaft 8mm REX {SHAFT_X[1] - SHAFT_X[0]:.0f} mm')
    ring_body(comp, *WHEEL_A, 96.0, WHEEL_BORE, 'Rhino 3614-0014-0096 A')
    ring_body(comp, *WHEEL_B, 96.0, WHEEL_BORE, 'Rhino 3614-0014-0096 B')
    ring_body(comp, *HUB_X, HUB_D, 8.0, 'Sonic hub 1309-0016-4008')
    for (x0, x1) in SPACERS:
        ring_body(comp, x0, x1, SPACER_D, 8.0, f'Spacer {x1 - x0:g} mm')
    (a0, a1), (b0, b1), dd = STEP_SPACER
    sp = ring_body(comp, a0, a1, SPACER_D, 8.0, 'Stepped spacer (printed)')
    add_ring(comp, sp, b0, b1, dd, 8.0)
    for (x0, x1) in ECLIPS:
        ring_body(comp, x0, x1, 11.8, 8.0, 'E-clip 2106 8mm REX')
    sprocket(comp, 'Sprocket 3302-4008-0014 (flywheel)')
    side = get_comp('Side Bearings')
    bearing(side, BRG_SIDE_M, 'Bearing 1611-0514-4008 side -x')
    bearing(side, BRG_SIDE_P, 'Bearing 1611-0514-4008 side +x')
    print('flywheel bodies', comp.bRepBodies.count)


def build_drive_v3():
    my, mz = MOTOR_C
    comp = get_comp('Motor 5203-2402-0001')
    cyl(comp, my, mz, PLATE_MX[1], PLATE_MX[1] + MOTOR_LEN, MOTOR_D, '5203-2402-0001 (107.7 long)')
    comp = get_comp('Motor Rotor')
    cyl(comp, my, mz, PLATE_MX[1] - MOTOR_SHAFT, PLATE_MX[1], 8.0, '5203 output shaft (23.5)')
    sprocket(comp, 'Sprocket 3302-4008-0014 (motor)', my, mz)
    comp = get_comp('Chain')
    ang = math.atan2(mz, my)
    r = SPROCKET_PD / 2

    def track(rr):
        pts = arc_pts(my, mz, rr, ang - math.pi / 2, ang + math.pi / 2, 24)
        pts += arc_pts(0, 0, rr, ang + math.pi / 2, ang + 3 * math.pi / 2, 24)
        return pts

    s = sketch_at(comp, CHAIN_ENV[0])
    poly(s, track(r + 4.0)); poly(s, track(r - 4.0))
    ext_op(comp, s, CHAIN_ENV[1] - CHAIN_ENV[0], NEW, pick=lambda p: p.profileLoops.count == 2,
           name=f'Chain {LINKS} links 8 mm pitch')
    print('motor', [round(v, 2) for v in MOTOR_C], 'x', PLATE_MX[1], '..', round(PLATE_MX[1] + MOTOR_LEN, 1), 'C', CHAIN_C)


def build_hardware_v3():
    comp = get_comp('Standoffs + Guide Pins')
    for i, (y, z) in enumerate(STANDOFFS):
        hex_post(comp, y, z, PLATE_MX[1], PLATE_PX[0], f'Standoff {i + 1} (12 hex M5, {PLATE_PX[0] - PLATE_MX[1]:.0f} mm)')
    py, pz = PIN_R * math.cos(PIN_TH * D2R), PIN_R * math.sin(PIN_TH * D2R)
    cyl(comp, py, pz, PLATE_MX[0], FAN_MX[0] + GROOVE_D - 1.0, PIN_D, 'Guide pin -x (dowel 3 mm)')
    print('hardware ok')


GROUNDED = ['Side Plates', 'Side Bearings', 'Standoffs + Guide Pins', 'Servo Cartridge Bracket',
            'Hood Servo 2000-0025-0003 (placeholder)', 'Motor 5203-2402-0001', 'Chain', 'Splice Plates']


def build_motion_v3():
    _cleanup_motion()
    plates = occ_by_name('Side Plates')
    for n in GROUNDED:
        o = occ_by_name(n)
        if o:
            o.isGrounded = True
    fly, hood = occ_by_name('Flywheel'), occ_by_name('Hood')
    _rigid('SV2 hood group', [hood, occ_by_name('Hood Ring Gear')])
    _revolute(J_FLY, fly, plates, _circ_edge(fly, 4.0, SHAFT_X[1]))
    _revolute(J_HOOD, hood, plates, _circ_edge(hood, HOOD_BORE / 2, FAN_PX[0]))
    pin = occ_by_name('Servo Pinion')
    _revolute(J_PIN, pin, plates, _circ_edge(pin, 1.7, PINION_X[1]))
    mot = occ_by_name('Motor Rotor')
    _revolute(J_MOT, mot, plates, _circ_edge(mot, 4.0, PLATE_MX[1] - MOTOR_SHAFT))
    build_links()
    print('motion ok')


COLORS = {
    'Side Plates': (70, 72, 82), 'Splice Plates': (110, 112, 122), 'Side Bearings': (190, 190, 196), 'Flywheel': (40, 175, 85),
    'Hood': (245, 130, 30), 'Hood Ring Gear': (40, 110, 230), 'Servo Pinion': (230, 45, 45),
    'Hood Servo 2000-0025-0003 (placeholder)': (28, 28, 32), 'Servo Cartridge Bracket': (150, 80, 215),
    'Motor 5203-2402-0001': (30, 175, 175), 'Motor Rotor': (190, 190, 196), 'Chain': (45, 45, 50),
    'Standoffs + Guide Pins': (205, 165, 70),
}
BODY_COLORS = {}


def apply_colors_v3():
    apply_colors()
    steel = _appearance('SV2 steel', (190, 190, 196))
    for o in root.occurrences:
        if o.component.name in ('Flywheel', 'Hood'):
            for b in o.component.bRepBodies:
                if not b.name.startswith(('Rhino', 'Hood (printed)', 'Stepped')):
                    b.appearance = steel


def _bodies():
    out = []
    for o in root.occurrences:
        if o.component.name.startswith('REF') or not o.isLightBulbOn:
            continue
        out += [(o.component.name, b) for b in o.bRepBodies]
    return out


def check_v3(alphas=(-45, -30, -15, 0, 5)):
    tbm = adsk.fusion.TemporaryBRepManager.get()
    allb = _bodies()
    hood = [b for c, b in allb if c in ('Hood', 'Hood Ring Gear')]
    other = [(c, b) for c, b in allb if c not in ('Hood', 'Hood Ring Gear')]
    out = []
    for i in range(len(allb)):
        for j in range(i + 1, len(allb)):
            a, b = allb[i][1], allb[j][1]
            if not a.boundingBox.intersects(b.boundingBox):
                continue
            ta, tb = tbm.copy(a), tbm.copy(b)
            tbm.booleanOperation(ta, tb, adsk.fusion.BooleanTypes.IntersectionBooleanType)
            v = ta.volume * 1000 if ta else 0.0
            if v > 0.01:
                out.append(f'STATIC {a.name} x {b.name}: {v:.2f}')
    for al in alphas:
        if al == 0:
            continue
        m = adsk.core.Matrix3D.create()
        m.setToRotation(al * D2R, adsk.core.Vector3D.create(1, 0, 0), P3.create(0, 0, 0))
        for hb in hood:
            t = tbm.copy(hb); tbm.transform(t, m)
            for c, f in other:
                if c == 'Servo Pinion':
                    continue
                tt, tf = tbm.copy(t), tbm.copy(f)
                tbm.booleanOperation(tt, tf, adsk.fusion.BooleanTypes.IntersectionBooleanType)
                if tt and tt.volume * 1000 > 0.01:
                    out.append(f'alpha {al}: {hb.name} x {f.name}: {tt.volume * 1000:.2f}')
    print('\n'.join(out) if out else 'no clashes')


def contacts_v3():
    mm = app.measureManager
    allb = _bodies()
    lonely = []
    for i, (c, b) in enumerate(allb):
        bb = b.boundingBox.copy()
        bb.expand(P3.create(bb.minPoint.x - 0.01, bb.minPoint.y - 0.01, bb.minPoint.z - 0.01))
        bb.expand(P3.create(bb.maxPoint.x + 0.01, bb.maxPoint.y + 0.01, bb.maxPoint.z + 0.01))
        near = [b2 for j, (c2, b2) in enumerate(allb) if j != i and bb.intersects(b2.boundingBox)]
        if not any(mm.measureMinimumDistance(b, b2).value * 10 < 0.02 for b2 in near):
            lonely.append(f'{c} / {b.name}')
    print('not touching anything:', lonely if lonely else 'none')


def ball_v3():
    tbm = adsk.fusion.TemporaryBRepManager.get()
    fixed = [b for c, b in _bodies() if c not in ('Hood', 'Hood Ring Gear', 'Flywheel')]
    R, rc = BALL_D / 20, (WHEEL_R + LINER_R_IN) / 20
    hits = {}
    for al in (-45, -30, -15, 0, 5):
        ti, to = math.radians(HOOD_TH[0] + al), math.radians(HOOD_TH[1] + al)
        pts = [(rc * math.cos(ti + (to - ti) * i / 12), rc * math.sin(ti + (to - ti) * i / 12)) for i in range(13)]
        ey, ez = pts[-1]; dy, dz = -math.sin(to), math.cos(to)
        pts += [(ey + dy * 2.5 * s, ez + dz * 2.5 * s) for s in range(1, 11)]
        iy, iz = pts[0]
        pts += [(iy, iz - 2.5 * s) for s in range(1, 6)]
        for (y, z) in pts:
            sph = tbm.createSphere(P3.create(LANE_C / 10, y, z), R)
            for b in fixed:
                ts = tbm.copy(sph)
                tbm.booleanOperation(ts, tbm.copy(b), adsk.fusion.BooleanTypes.IntersectionBooleanType)
                if ts and ts.volume > 1e-5:
                    hits[(al, b.name)] = hits.get((al, b.name), 0) + 1
    print('ball vs fixed parts:', hits if hits else 'clear')


def build_v3():
    _cleanup_motion()
    archive_originals()
    build_params()
    build_plates()
    build_hood_v3()
    build_flywheel_v3()
    build_gears()
    build_servo()
    build_bracket()
    build_drive_v3()
    build_hardware_v3()


# ---------------- nuts instead of heat-set inserts ----------------
M4_NUT_AF, M4_NUT_T = 7.3, 3.2          # M4 hex nut 7 mm A/F, pocket +0.3
NUT_POCKET_D = 3.4
SECTOR_BOLTS = [(105, 3), (105, 32), (105, 61)]   # ring -> hood, below the liner (r 114.6) so the nut pocket is on the open plate face


def hex_pts(y, z, af, rot=0.0):
    rc = af / math.sqrt(3)
    return [(y + rc * math.cos(rot + k * math.pi / 3), z + rc * math.sin(rot + k * math.pi / 3)) for k in range(6)]


def _ring_bolt_holes(comp, hood):
    # Ø4.3 through the +x fan plate, hex nut pocket 3.4 deep from its inner (lane) face
    s = sketch_at(comp, FAN_PX[0]); s[0].name = 'Ring bolt holes'
    for r, th in SECTOR_BOLTS:
        circle(s, r * math.cos(th * D2R), r * math.sin(th * D2R), M4)
    ext_op(comp, s, FAN_T, CUT, target=hood, pick=lambda p: True)
    s = sketch_at(comp, FAN_PX[0]); s[0].name = 'Ring nut pockets'
    for r, th in SECTOR_BOLTS:
        poly(s, hex_pts(r * math.cos(th * D2R), r * math.sin(th * D2R), M4_NUT_AF, th * D2R))
    ext_op(comp, s, NUT_POCKET_D, CUT, target=hood, pick=lambda p: True)


_build_hood_v3_base = build_hood_v3


def build_hood_v3():
    _build_hood_v3_base()
    occ = occ_by_name('Hood')
    comp = occ.component
    _ring_bolt_holes(comp, comp.bRepBodies.itemByName('Hood (printed)'))
    print('ring bolt holes + nut pockets cut')
    build_counter_roller(comp, comp.bRepBodies.itemByName('Hood (printed)'))
    build_boss_collars(comp, comp.bRepBodies.itemByName('Hood (printed)'))


# outboard collars round the hood bearings: thicker boss without touching the spinning stack
COLLAR_D = 2 * HUB_R - 6.0              # Ø34
COLLAR_BORE = BRG_FL_D + 1.0            # Ø16, clears the Ø15 flange
COLLAR_M = (PLATE_MX[1] + 1.0, FAN_MX[0])   # -81..-79, 1 mm off the -x side plate
COLLAR_P = (FAN_PX[1], FAN_PX[1] + 5.0)     # 11..16, round the flange and the 19 mm spacer


def build_boss_collars(comp, hood):
    for x0, x1 in (COLLAR_M, COLLAR_P):
        s = sketch_at(comp, x0); s[0].name = f'Boss collar {x0:g}'
        circle(s, 0, 0, COLLAR_D); circle(s, 0, 0, COLLAR_BORE)
        ext_op(comp, s, x1 - x0, JOIN, target=hood, pick=lambda p: p.profileLoops.count == 2)
    print('boss collars added')


# ---------------- passive counter roller at the hood exit ----------------
# Printed roller fixed on an 8 mm REX shaft (120 mm stock cut to CR_SHAFT_X), spinning in 2x goBILDA
# 1611-0514-4008 flanged bearings: one in the -x fan plate, one in a printed arm inside the lane.
# Its surface sits on the liner radius, so the squeeze at the roller matches the liner (SQUEEZE).
# Stack along x: bearing (-x plate) | spacer | roller | spacer | e-clip | bearing (arm) | e-clip.
# The shaft is located by the two clips either side of the arm bearing; the -x end just floats in its bearing,
# which keeps it 1.7 mm off the -x side plate (review: was 0.5) and leaves 2 mm of shaft past the outer clip.
CR_TH = 66.0                            # deg at alpha 0; hood exit is HOOD_TH[1] = 72
CR_D = 26.0
CR_R = LINER_R_IN + CR_D / 2            # 129.1 roller centre radius
CR_LOBE_R = 11.0                        # plate/arm material round the Ø14 bearing bore
# The servo bracket (x >= 2, r >= 126) sweeps through the +x end at alpha -45, so everything stays at x < 2:
# the +x end sits in a printed arm inside the lane instead of the +x fan plate.
CR_ARM_X = (-9.0, -3.0)
CR_BRG_M = (-80.0, -75.0, True)         # flange on the -x plate's outer face (-79)
CR_BRG_P = (-7.0, -2.0, False)          # flange on the arm's +x face (-3)
CR_SP_M = (-75.0, -72.0)                # Ø10 spacer, through the plate bore to the roller
CR_X = (-72.0, -10.0)                   # roller, 1 mm clear of the plate (-73) and arm (-9) faces
CR_SP_P = (-10.0, -7.7)                 # 2.3 mm spacer, roller to inner clip
CR_ECLIPS = [(-7.7, -7.0), (-2.0, -1.3)]   # both on the arm bearing; grooves 2.0 and 7.7 mm from the +x end
CR_SHAFT_X = (-80.3, 0.7)               # 81 mm, cut from 120 mm REX; +x end stays under x 2 (servo bracket)
CR_WINDOW_D = CR_D + 3.0                # pocket cut in the liner/ribs round the roller


# REX bore, same numbers as parts/rex-hex-sleeve.js: shaft is 7.0 across flats, 8.0 over the ground tips
REX_BORE_AF, REX_BORE_D = 7.25, 8.25


def rex_bore(comp, body, x0, x1, cy, cz):
    """Turn a round REX_BORE_D bore into the REX shape: fill the six segments outside the 7.25 A/F flats."""
    s = sketch_at(comp, x0); s[0].name = 'REX bore flats'
    circle(s, cy, cz, REX_BORE_D)
    poly(s, hex_pts(cy, cz, REX_BORE_AF, 0.0))
    ext_op(comp, s, x1 - x0, JOIN, target=body, pick=lambda p: 0.5 < p.areaProperties().area * 100 < 3.0)



def rex_flats(comp, body, x0, x1, cy, cz):
    """Cut the six 7.0 A/F flats into a round Ø8 shaft body so it matches a real REX shaft."""
    s = sketch_at(comp, x0); s[0].name = 'REX shaft flats'
    circle(s, cy, cz, 8.0)
    poly(s, hex_pts(cy, cz, 7.0, 0.0))
    ext_op(comp, s, x1 - x0, CUT, target=body, pick=lambda p: 0.5 < p.areaProperties().area * 100 < 3.0)


def build_counter_roller(comp, hood):
    cy, cz = CR_R * math.cos(CR_TH * D2R), CR_R * math.sin(CR_TH * D2R)
    lobe = arc_pts(cy, cz, CR_LOBE_R, 0, 2 * math.pi, 36)[:-1]
    root = arc_pts(0, 0, HOOD_R_OUT - 2, (CR_TH - 16) * D2R, (CR_TH + 6) * D2R, 12)
    # lobe on the -x fan plate
    s = sketch_at(comp, FAN_MX[0])
    poly(s, _hull(lobe + root))
    ext_op(comp, s, FAN_T, JOIN, target=hood, pick=lambda p: True)
    # window through the liner and ribs (lane only)
    s = sketch_at(comp, LANE[0]); s[0].name = 'Counter roller window'
    circle(s, cy, cz, CR_WINDOW_D)
    ext_op(comp, s, LANE[1] - LANE[0], CUT, target=hood, pick=lambda p: True)
    # +x arm, rooted on the liner either side of the window
    s = sketch_at(comp, CR_ARM_X[0]); s[0].name = 'Counter roller arm'
    poly(s, _hull(lobe + arc_pts(0, 0, LINER_R_OUT - 1, (CR_TH - 18) * D2R, (CR_TH + 6) * D2R, 12)))
    ext_op(comp, s, CR_ARM_X[1] - CR_ARM_X[0], JOIN, target=hood, pick=lambda p: True)
    # Ø14 bearing bores (light press) in the -x plate and the arm
    for x0, x1 in ((FAN_MX[0], FAN_MX[1]), CR_ARM_X):
        s = sketch_at(comp, x0); circle(s, cy, cz, HOOD_BORE)
        ext_op(comp, s, x1 - x0, CUT, target=hood, pick=lambda p: True)
    # roller (REX bore), spacers, bearings, e-clips, shaft
    roller = ring_body(comp, CR_X[0], CR_X[1], CR_D, REX_BORE_D, 'Counter roller (printed, REX bore)', cy, cz)
    rex_bore(comp, roller, CR_X[0], CR_X[1], cy, cz)
    for x0, x1 in (CR_SP_M, CR_SP_P):
        ring_body(comp, x0, x1, SPACER_D, 8.0, f'Spacer {x1 - x0:g} mm roller', cy, cz)
    for spec, n in ((CR_BRG_M, '-x'), (CR_BRG_P, '+x')):
        x0, x1, fl0 = spec
        if fl0:
            b = ring_body(comp, x0, x0 + BRG_FL_T, BRG_FL_D, 8.0, f'Bearing 1611-0514-4008 roller {n}', cy, cz)
            add_ring(comp, b, x0 + BRG_FL_T, x1, BRG_OD, 8.0, cy, cz)
        else:
            b = ring_body(comp, x0, x1 - BRG_FL_T, BRG_OD, 8.0, f'Bearing 1611-0514-4008 roller {n}', cy, cz)
            add_ring(comp, b, x1 - BRG_FL_T, x1, BRG_FL_D, 8.0, cy, cz)
    for x0, x1 in CR_ECLIPS:
        ring_body(comp, x0, x1, 11.8, 8.0, 'E-clip 2106 8mm REX roller', cy, cz)
    shaft = ring_body(comp, CR_SHAFT_X[0], CR_SHAFT_X[1], 8.0, None,
                      f'Shaft 8mm REX roller {CR_SHAFT_X[1] - CR_SHAFT_X[0]:.0f} mm (cut from 120)', cy, cz)
    rex_flats(comp, shaft, CR_SHAFT_X[0], CR_SHAFT_X[1], cy, cz)
    print('counter roller at r', CR_R, 'th', CR_TH, 'yz', round(cy, 1), round(cz, 1))


def build_bracket():
    # same shape as before; plain Ø4.3 holes for through-bolts and nuts (no heat-set inserts)
    comp = get_comp('Servo Cartridge Bracket')
    ring = []
    for ly, lz in BRACKET_LEGS:
        ring += [(round(ly + 5.5 * math.cos(k * math.pi / 18), 4), round(lz + 5.5 * math.sin(k * math.pi / 18), 4)) for k in range(36)]
    s = sketch_at(comp, BRACKET_WALL_X[0]); s[0].name = 'Bracket wall'
    poly(s, _hull(ring))
    y0, y1, z0, z1 = SERVO_BODY
    poly(s, [(y0 - 0.3, z0 - 0.3), (y1 + 0.3, z0 - 0.3), (y1 + 0.3, z1 + 0.3), (y0 - 0.3, z1 + 0.3)])
    for h in SERVO_HOLES:
        circle(s, h[0], h[1], M4)                  # tab bolts: head on the +x face, nut under the servo tab
    for ly, lz in BRACKET_LEGS:
        circle(s, ly, lz, M4)                      # leg bolts pass through the wall, nut on its -x face
    wall = ext_op(comp, s, BRACKET_WALL_X[1] - BRACKET_WALL_X[0], NEW, name='Servo cartridge bracket')
    legs = adsk.core.ObjectCollection.create()
    for i, (ly, lz) in enumerate(BRACKET_LEGS):
        legs.add(ring_body(comp, BRACKET_WALL_X[1], PLATE_PX[0], 10.0, M4, f'leg {i + 1}', ly, lz))
    ci = comp.features.combineFeatures.createInput(wall, legs)
    ci.operation = JOIN
    comp.features.combineFeatures.add(ci)
    print('bracket: through-holes for M4 bolts + nuts')


# ---------------- pinion: 25T spline bore ----------------
_build_gears_base = build_gears
_build_servo_base = build_servo
PLATE_T = 6.0
SPLINE_N, SPLINE_TIP_D, SPLINE_ROOT_D = 25, 6.0, 5.4   # goBILDA 25T servo spline (~5.9 major); print, then tune
SPLINE_DEPTH = 3.0                                      # spline reaches x 16; last 1 mm is a cap for the M3 screw


def build_gears():
    _build_gears_base()
    comp = occ_by_name('Servo Pinion').component
    pin = comp.bRepBodies.item(0)
    cy, cz = PIN_C
    # fill the old Ø6 placeholder bore, then cut the star from the servo side and an M3 hole through the cap
    s = sketch_at(comp, PINION_X[0]); circle(s, cy, cz, 6.0)
    ext_op(comp, s, PINION_X[1] - PINION_X[0], JOIN, target=pin, pick=lambda p: p.profileLoops.count == 1 and p.areaProperties().area * 100 < 30)
    pts = []
    for k in range(SPLINE_N * 2):
        r = (SPLINE_TIP_D if k % 2 == 0 else SPLINE_ROOT_D) / 2
        a = k * math.pi / SPLINE_N
        pts.append((cy + r * math.cos(a), cz + r * math.sin(a)))
    s = sketch_at(comp, PINION_X[0]); poly(s, pts)
    ext_op(comp, s, SPLINE_DEPTH, CUT, target=pin, pick=lambda p: True)
    s = sketch_at(comp, PINION_X[0]); circle(s, cy, cz, 3.4)
    ext_op(comp, s, PINION_X[1] - PINION_X[0], CUT, target=pin, pick=lambda p: True)
    print('pinion: 25T spline bore + M3 cap')


def build_servo():
    _build_servo_base()
    comp = occ_by_name('Hood Servo 2000-0025-0003 (placeholder)').component
    sp = comp.bRepBodies.itemByName('Servo spline (hub fit)')
    if sp:
        sp.deleteMe()
    cyl(comp, PIN_C[0], PIN_C[1], SERVO_TOP_X, PINION_X[0] + SPLINE_DEPTH, SPLINE_ROOT_D, 'Servo spline 25T (root dia)')


# ---------------- side plates split at y=100 with splice plates ----------------
SPLIT_Y = 100.0
SPLICE = (75.0, 125.0, -120.0, 55.0)           # y0, y1, z0, z1
SPLICE_HOLES = [(y, z) for y in (87.5, 112.5) for z in (-105.0, -30.0, 45.0)]
CBORE_D, CBORE_DEPTH = 8.0, 2.5                # M4 button head sits flush on the plate's inner face


def split_plates():
    comp = occ_by_name('Side Plates').component
    pm = comp.bRepBodies.itemByName('Side plate -x (chain)')
    pp = comp.bRepBodies.itemByName('Side plate +x (servo)')
    for body, x0, x1 in ((pm, PLATE_MX[0], PLATE_MX[1]), (pp, PLATE_PX[0], PLATE_PX[1])):
        s = sketch_at(comp, x0)
        for h in SPLICE_HOLES:
            circle(s, h[0], h[1], M4)
        ext_op(comp, s, x1 - x0, CUT, target=body, pick=lambda p: True)
    # counterbores on the inner faces (-x plate inner = -82, +x plate inner = 29)
    s = sketch_at(comp, PLATE_MX[1] - CBORE_DEPTH)
    for h in SPLICE_HOLES:
        circle(s, h[0], h[1], CBORE_D)
    ext_op(comp, s, CBORE_DEPTH, CUT, target=pm, pick=lambda p: True)
    s = sketch_at(comp, PLATE_PX[0])
    for h in SPLICE_HOLES:
        circle(s, h[0], h[1], CBORE_D)
    ext_op(comp, s, CBORE_DEPTH, CUT, target=pp, pick=lambda p: True)
    # split each plate on the plane y = SPLIT_Y
    pi = comp.constructionPlanes.createInput()
    pi.setByOffset(comp.xZConstructionPlane, V.createByReal(SPLIT_Y * CM))
    pl = comp.constructionPlanes.add(pi); pl.isLightBulbOn = False
    for body in (pm, pp):
        si = comp.features.splitBodyFeatures.createInput(body, pl, True)
        comp.features.splitBodyFeatures.add(si)
    for b in comp.bRepBodies:
        x = b.boundingBox
        side = '-x' if x.minPoint.x < 0 else '+x'
        part = 'front' if x.minPoint.y * 10 < SPLIT_Y - 1 else 'rear'
        b.name = f'Side plate {side} {part}'
    # splice plates on the outer faces
    sc = get_comp('Splice Plates')
    for name, x0 in (('Splice plate -x', PLATE_MX[0] - PLATE_T), ('Splice plate +x', PLATE_PX[1])):
        s = sketch_at(sc, x0)
        y0, y1, z0, z1 = SPLICE
        poly(s, [(y0, z0), (y1, z0), (y1, z1), (y0, z1)])
        for h in SPLICE_HOLES:
            circle(s, h[0], h[1], M4)
        ext_op(sc, s, PLATE_T, NEW, name=name)
    print('plates split:', [(b.name, [round(v, 0) for v in (b.boundingBox.minPoint.y * 10, b.boundingBox.maxPoint.y * 10)]) for b in comp.bRepBodies])


# ---------------- feed wheel under the flywheel (holes drilled into the existing side plates) ----------------
# The ball comes straight up at y 82.05 (the ball_v3 column at alpha 0) and rides a printed backstop on its +y side.
# A goBILDA 3613-4008-0032 Gecko (Ø32, 8 mm REX bore, 30A) pinches it 3 mm against the backstop and lifts it into the flywheel.
# Drive: 1:1 from the flywheel shaft by a second 14T 3302 sprocket outboard of the first; 32 links at exactly 72.0 mm centres.
# Sizing, tolerance stack and DFM notes: FEED-WHEEL.md.
COL_Y = (WHEEL_R + LINER_R_IN) / 2                      # 82.05 ball column
FEED_BACKSTOP_Y = COL_Y + BALL_D / 2                    # 117.6 backstop face (ball touches it, no squeeze)
GECKO_D, GECKO_W = 32.0, 15.0                           # GECKO_W PLACEHOLDER: not on goBILDA's page, measure the wheel
FEED_SQUEEZE = 3.0
FEED_Y = FEED_BACKSTOP_Y - BALL_D + FEED_SQUEEZE - GECKO_D / 2      # 33.5
FEED_C = (32 - SPROCKET_N) * CHAIN_P / 2                            # 72.0 (32 links, 1:1)
FEED_Z = -math.sqrt(FEED_C ** 2 - FEED_Y ** 2)                      # -63.73
FEED_WHEELS = [(LANE_C - GECKO_W, LANE_C), (LANE_C, LANE_C + GECKO_W)]   # 2 wheels side by side on the lane centre
FEED_SPR_PLATE, FEED_SPR_HUB = (-106.6, -103.8), (-114.6, -106.6)  # 2nd chain plane, hub outboard, on both shafts
FEED_CHAIN_ENV = (-109.2, -101.2)                                   # 2.8 mm outside the flywheel chain (-98.4)
FEED_BRG_M, FEED_BRG_P = (-89.0, -84.0, True), (31.0, 36.0, False)  # same seats as the flywheel's side bearings
FEED_SPACERS = [(-103.8, -89.0), (-84.0, FEED_WHEELS[0][0]), (FEED_WHEELS[1][1], 31.0), (36.0, 37.0)]
FEED_ECLIPS = [(-115.3, -114.6), (37.0, 37.7)]
FEED_SHAFT_X = (-117.8, 40.2)                                       # 158, cut from REX stock
SHAFT_X = (-117.8, 41.0)                                            # flywheel shaft +10.8 for the 2nd sprocket (158.8)
ECLIPS = [(-115.3, -114.6), (37.0, 37.7)]                           # -x clip moves outboard of the 2nd sprocket hub
BACKSTOP = (PLATE_MX[1], PLATE_PX[0], FEED_BACKSTOP_Y, 138.0, -90.0, -52.0)   # x0 x1 y0 y1 z0 z1; top stays r 128.7 (ring tips 126)
BACKSTOP_HOLES = [(131.0, -82.0), (131.0, -60.0)]                   # y 131 so the M4 heads clear the splice plate edge (y 125)
BACKSTOP_CHAMFER = 4.0                                              # lead-in on the ball face's bottom edge
JIG_T = 5.0
JIG_PILOT = 4.2                                                     # Ø4 pilot drill guide
JIG_PTS = [(0.0, 0.0, 14.1), (STANDOFFS[0][0], STANDOFFS[0][1], M5), (FEED_Y, FEED_Z, JIG_PILOT)] + \
          [(y, z, JIG_PILOT) for y, z in BACKSTOP_HOLES]
J_FEED = 'SV2 Feed'


def sprocket_at(comp, name, plate, hub, y=0.0, z=0.0):
    b = ring_body(comp, plate[0], plate[1], SPROCKET_OD, 8.0, name, y, z)
    add_ring(comp, b, hub[0], hub[1], SPR_HUB_D, 8.0, y, z)
    return b


def build_feed_v3():
    fy, fz = FEED_Y, FEED_Z
    # 2nd sprocket on the flywheel shaft (needs the longer SHAFT_X: rebuild the flywheel first)
    sprocket_at(occ_by_name('Flywheel').component, 'Sprocket 3302-4008-0014 (feed drive)', FEED_SPR_PLATE, FEED_SPR_HUB)
    comp = get_comp('Feed Wheel')
    shaft = ring_body(comp, FEED_SHAFT_X[0], FEED_SHAFT_X[1], 8.0, None,
                      f'Shaft 8mm REX feed {FEED_SHAFT_X[1] - FEED_SHAFT_X[0]:.0f} mm', fy, fz)
    rex_flats(comp, shaft, FEED_SHAFT_X[0], FEED_SHAFT_X[1], fy, fz)
    for i, (x0, x1) in enumerate(FEED_WHEELS):
        ring_body(comp, x0, x1, GECKO_D, 8.0, f'Gecko 3613-4008-0032 {i + 1}', fy, fz)
    for (x0, x1) in FEED_SPACERS:
        ring_body(comp, x0, x1, SPACER_D, 8.2, f'Spacer {x1 - x0:.1f} mm feed (printed)', fy, fz)
    for (x0, x1) in FEED_ECLIPS:
        ring_body(comp, x0, x1, 11.8, 8.0, 'E-clip 2106 8mm REX feed', fy, fz)
    sprocket_at(comp, 'Sprocket 3302-4008-0014 (feed)', FEED_SPR_PLATE, FEED_SPR_HUB, fy, fz)
    bc = get_comp('Feed Bearings')
    for spec, n in ((FEED_BRG_M, '-x'), (FEED_BRG_P, '+x')):
        x0, x1, fl0 = spec
        if fl0:
            b = ring_body(bc, x0, x0 + BRG_FL_T, BRG_FL_D, 8.0, f'Bearing 1611-0514-4008 feed {n}', fy, fz)
            add_ring(bc, b, x0 + BRG_FL_T, x1, BRG_OD, 8.0, fy, fz)
        else:
            b = ring_body(bc, x0, x1 - BRG_FL_T, BRG_OD, 8.0, f'Bearing 1611-0514-4008 feed {n}', fy, fz)
            add_ring(bc, b, x1 - BRG_FL_T, x1, BRG_FL_D, 8.0, fy, fz)
    # chain envelope (8 wide), flywheel -> feed shaft
    cc = get_comp('Feed Chain')
    ang, r = math.atan2(fz, fy), SPROCKET_PD / 2

    def track(rr):
        return arc_pts(fy, fz, rr, ang - math.pi / 2, ang + math.pi / 2, 24) + \
            arc_pts(0, 0, rr, ang + math.pi / 2, ang + 3 * math.pi / 2, 24)

    s = sketch_at(cc, FEED_CHAIN_ENV[0])
    poly(s, track(r + 4.0)); poly(s, track(r - 4.0))
    ext_op(cc, s, FEED_CHAIN_ENV[1] - FEED_CHAIN_ENV[0], NEW, pick=lambda p: p.profileLoops.count == 2,
           name='Chain 32 links 8 mm pitch (feed)')
    build_backstop()
    drill_plates()
    for n in ('Feed Bearings', 'Feed Chain', 'Feed Backstop'):
        if n not in GROUNDED:
            GROUNDED.append(n)
        occ_by_name(n).isGrounded = True
    print('feed wheel at', round(fy, 2), round(fz, 2), 'C', round(math.hypot(fy, fz), 3),
          'flywheel gap', round(math.hypot(fy, fz) - WHEEL_R - GECKO_D / 2, 1))


def build_backstop():
    comp = get_comp('Feed Backstop')
    x0, x1, y0, y1, z0, z1 = BACKSTOP
    c = BACKSTOP_CHAMFER
    s = sketch_at(comp, x0); s[0].name = 'Backstop profile'
    poly(s, [(y0, z0 + c), (y0 + c, z0), (y1, z0), (y1, z1), (y0, z1)])   # chamfered bottom edge on the ball face
    bar = ext_op(comp, s, x1 - x0, NEW, name='Feed backstop (printed)')
    for xs in (x0, x1 - 10.0):                                             # M4 heat-set insert pockets, 10 deep, both ends
        s = sketch_at(comp, xs)
        for (y, z) in BACKSTOP_HOLES:
            circle(s, y, z, INSERT_D)
        ext_op(comp, s, 10.0, CUT, target=bar, pick=lambda p: True)
    return bar


def drill_plates():
    comp = occ_by_name('Side Plates').component
    for b in list(comp.bRepBodies):
        x0, x1 = (PLATE_MX if b.boundingBox.minPoint.x < 0 else PLATE_PX)
        s = sketch_at(comp, x0)
        if 'front' in b.name:
            circle(s, FEED_Y, FEED_Z, BRG_D)
        else:
            for (y, z) in BACKSTOP_HOLES:
                circle(s, y, z, M4)
        ext_op(comp, s, x1 - x0, CUT, target=b, pick=lambda p: True)
    print('plates drilled')


def build_feed_jig():
    """Flat printed drill jig on a side plate's inner face; flip it over for the other plate.
    Located by a Ø13.9 plug through the jig into the 2 mm bearing recess of the flywheel bore, and an M5 bolt in standoff hole 1."""
    comp = get_comp('Feed Drill Jig')
    ring = []
    for (y, z, d) in JIG_PTS:
        ring += [(y + 10.0 * math.cos(k * math.pi / 18), z + 10.0 * math.sin(k * math.pi / 18)) for k in range(36)]
    s = sketch_at(comp, PLATE_MX[1]); s[0].name = 'Jig outline'
    poly(s, _hull(ring))
    for (y, z, d) in JIG_PTS:
        circle(s, y, z, d)
    jig = ext_op(comp, s, JIG_T, NEW, name='Feed drill jig (printed)')
    plug = ring_body(comp, PLATE_MX[1] + JIG_T, PLATE_MX[1] + JIG_T + 3.0, 20.0, None, 'Jig locator plug (printed)')
    s = sketch_at(comp, PLATE_MX[1] - 1.5)
    circle(s, 0, 0, 13.9)
    ext_op(comp, s, JIG_T + 1.5, JOIN, target=plug)
    occ_by_name('Feed Drill Jig').isLightBulbOn = False
    return jig


def feed_motion_v3():
    o = occ_by_name('Feed Wheel')
    _revolute(J_FEED, o, occ_by_name('Side Plates'), _circ_edge(o, SPACER_D / 2, FEED_SPACERS[-1][1]))   # shaft ends have REX flats
    link('SV2 feed chain 1:1', J_FLY, '360 deg', J_FEED, '360 deg', False)
    print('feed motion ok')


def ball_feed_v3():
    """Ball (Ø71.1 - 0.2) up the column y COL_Y from z -110 to the flywheel. Expect only the Gecko wheels (squeeze)."""
    tbm = adsk.fusion.TemporaryBRepManager.get()
    fixed = [(c, b) for c, b in _bodies() if c not in ('Hood', 'Hood Ring Gear', 'Flywheel')]
    hits = {}
    for i in range(39):
        z = -110.0 + 2.5 * i
        sph = tbm.createSphere(P3.create(LANE_C / 10, COL_Y / 10, z / 10), (BALL_D - 0.2) / 20)
        for c, b in fixed:
            ts = tbm.copy(sph)
            tbm.booleanOperation(ts, tbm.copy(b), adsk.fusion.BooleanTypes.IntersectionBooleanType)
            if ts and ts.volume > 1e-5:
                hits.setdefault(b.name, []).append(round(z))
    print('ball up the column hits:', {k: (min(v), max(v)) for k, v in hits.items()} if hits else 'none')


def export_feed_stls(folder=r'C:\Users\Adamh\OneDrive\Desktop\FTC-Robot\Mechanical\shooter-v2\print'):
    em = design.exportManager
    for occ_name, body_name, fn in (('Feed Backstop', 'Feed backstop (printed)', 'feed-backstop.stl'),
                                    ('Feed Drill Jig', 'Feed drill jig (printed)', 'feed-drill-jig.stl'),
                                    ('Feed Drill Jig', 'Jig locator plug (printed)', 'feed-jig-plug.stl')):
        b = occ_by_name(occ_name).component.bRepBodies.itemByName(body_name)
        o = em.createSTLExportOptions(b, folder + '\\' + fn)
        o.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementHigh
        em.execute(o)
    print('exported feed STLs')
