# shooter v4: motor under the servo on goBILDA 1121 low-side U-channel, servo in a goBILDA 1805-0043-0001
# servo block on the +x rail, two idle rollers on 6 mm rods, 12 mm ring gear printed with the hood,
# four snap-fit hood bearings, two M5 tie rods.
# Builds into its OWN new Fusion document. It never edits `shooter v2` (see guard()).
#
# In Fusion:  g = {}; exec(open(r'...\build_v4.py').read(), g)
#             g['new_doc_v4']()                       # once, creates and activates the v4 document
#             g['build_all_v4']()                     # or one build_*_v4() per call
#             g['build_motion_v4'](); g['apply_colors_v4']()
# Checks: check_static_v4, sweep_v4, mesh_v4, contacts_v4, ball_v4, ball_feed_v4, report_v4.
#
# Frame: x = flywheel shaft; (y, z) from the flywheel axis; the ball leaves toward -y; +z is up. mm.
# Loads build_v3.py (which loads build_addons.py) for the helpers, then replaces the layout.
import math, adsk.core, adsk.fusion

V4_DIR = r'C:\Users\Adamh\OneDrive\Desktop\FTC-Robot\Mechanical\shooter-v2'
exec(open(V4_DIR + r'\build_v3.py').read(), globals())

# ---------------- channel frame (goBILDA 1121, measured from goBILDA STEP models) ----------------
CH_TH = -20.0                                   # channel line, tilted down toward the back
CH_U = (math.cos(CH_TH * D2R), math.sin(CH_TH * D2R))
CH_N = (-CH_U[1], CH_U[0])
CH_FRONT = -48.0                                # both channels start 48 ahead of the axis (wheel radius)
CH_LEN_M, CH_LEN_P = 240.0, 192.0               # 1121-0009-0240 (motor side), 1121-0007-0192


def at(a, o=0.0):
    """(y, z) at `a` along the channel line from the flywheel axis, `o` above it."""
    return (a * CH_U[0] + o * CH_N[0], a * CH_U[1] + o * CH_N[1])


MOTOR_A = 168.0                                 # 7 bores x 24: 56 chain links, 14T/14T
MOTOR_C = at(MOTOR_A)
TIE_A, TIE_O = 136.0, 8.0                       # an existing Ø4 grid hole, drilled to 5.5; clear of pinion and chain
TIE = at(TIE_A, TIE_O)
FRONT_TIE = (-42.0, -45.0)                      # (y, z) of the second rod: through the plates only, below the
                                                # channel front (every front channel hole lies inside the wheel)
PEGS = [(-32.0, 16.0), (-32.0, -16.0), (88.0, 16.0), (112.0, -16.0)]   # printed pegs into channel holes
PEG_D, PEG_LOOSE_D, PEG_L = 3.7, 3.5, 2.3
PEG_TIGHT = (112.0, -16.0)                      # one peg clocks the plate, the others only guide (print shrink)

# ---------------- x stack ----------------
LANE = (-69.5, 5.5)                             # 75 mm ball lane
LANE_C = (LANE[0] + LANE[1]) / 2                # -32
SIDE_M = (-80.3, -69.5)                         # hood -x side: 10 + 0.8 so its bed-face hooks sit flush
SIDE_P = (5.5, 15.5)
RING_X = (5.5, 17.5)                            # 12 thick (was 6), one piece with the +x side
PLATE_MX = (-85.0, -81.0)                       # 4 thick
PLATE_PX = (18.5, 21.5)                         # 3 thick
WEB_M, WEB_P = (-87.5, -85.0), (21.5, 24.0)
FLG_M, FLG_P = (-97.0, -87.5), (24.0, 33.5)

# bearings: (x0, x1, flange at x0?)
BRG_SIDE_M = (-88.5, -83.5, True)               # flywheel bearings sit in the channel bores
BRG_SIDE_P = (20.0, 25.0, False)
BRG_HOOD = [(-79.5, -74.5, True), (-74.5, -69.5, False), (5.5, 10.5, True), (10.5, 15.5, False)]

WHEEL_A, WHEEL_B, WHEEL_BORE = (-68.0, -36.0), (-36.0, -4.0), 14.0
HUB_X, HUB_D = (-4.0, 4.0), 32.0
SLEEVE_NOSE, SLEEVE_BODY = (-69.5, -68.0), (-68.0, -4.0)     # Ø10 past the hooks, then Ø13.8 through both wheels
SLEEVE_D = 13.8
SPR_PLATE, SPR_HUB = (-104.9, -102.1), (-102.1, -94.1)       # drive sprockets, hubs inboard
FEED_SPR_PLATE, FEED_SPR_HUB = (-114.9, -112.1), (-122.9, -114.9)
CHAIN_ENV, FEED_CHAIN_ENV = (-107.5, -99.5), (-117.5, -109.5)
LINKS = 56
SPACERS = [(-112.1, -104.9), (-94.1, -88.5), (-83.5, -79.5), (4.0, 5.5), (15.5, 20.0)]
ECLIPS = [(-123.6, -122.9), (25.0, 25.7)]
SHAFT_X = (-125.0, 27.0)

MOTOR_D, MOTOR_LEN, MOTOR_SHAFT = 37.7, 107.5, 23.5
MOTOR_X = (PLATE_MX[0], PLATE_MX[0] + MOTOR_LEN)             # face on the channel web, back 1.0 past the +x plate
MOTOR_SPACER = (-94.1, -85.0)                    # through the Ø14 web bore onto the motor face

# feed wheel: same (y, z) as before
GECKO_W = 15.0                                               # PLACEHOLDER: measure the wheel
FEED_WHEELS = [(LANE_C - GECKO_W, LANE_C), (LANE_C, LANE_C + GECKO_W)]
FEED_BRG_M, FEED_BRG_P = (-86.0, -81.0, True), (18.5, 23.5, False)
FEED_SPACERS = [(-112.1, -86.0), (-81.0, FEED_WHEELS[0][0]), (FEED_WHEELS[1][1], 18.5)]
FEED_ECLIPS = [(-123.6, -122.9), (23.5, 24.2)]
FEED_SHAFT_X = (-125.0, 25.5)

# ---------------- hood ----------------
SIDE_TH = (-2.0, 76.0)                          # side plates reach past both rollers
LINER_TH = (-2.0, 62.0)                         # liner ends where the rollers take over (was 72)
SIDE_R_M, SIDE_R_P = 120.0, 121.5               # +x side backs the ring teeth to their root
HUB_R = 20.0
RIB_X = [(-53.0, -49.0), (-15.0, -11.0)]
RIB_R = 124.0
SECTOR_K = range(-4, 18)                        # 22 teeth centred -14.1..46.9 deg: 5.8 deg past the mesh point at both stops
ROLLER_TH = (66.0, 73.0)
ROLLER_D, ROLLER_BORE = 13.0, 7.0               # half of the old Ø26 roller; circular 7.0 bore
ROLLER_R = LINER_R_IN + ROLLER_D / 2 - (ROLLER_BORE - 6.0) / 2    # 122.1: on the liner radius once the ball pushes
                                                                 # the roller out on its rod
ROLLER_C = [(ROLLER_R * math.cos(t * D2R), ROLLER_R * math.sin(t * D2R)) for t in ROLLER_TH]
ROLLER_X = (LANE[0] + 0.3, LANE[1] - 0.3)       # 74.4 long
ROD_D, ROD_X = 6.0, (-76.5, 8.5)                # round M4 female-threaded rod, 85 long
ROD_HOLE = 6.1
ROD_CB_X = (SIDE_M[0], -78.0)                   # Ø8.5 counterbore for the M4 head, 1.5 web behind it
LOBE_R_M, BOSS_R_P = 6.0, 4.5
BOSS_X_P = (5.5, 9.5)                           # +x rod boss; the bore runs through so the rod loads from +x
GROOVE_W = 3.9                                  # 0.45 each side of the Ø3 guide pin (was 3.2)
GROOVE_END = (GROOVE_W - 3.2) / 2 / PIN_R       # rad off each groove end: stops stay at alpha +5 / -45

# bearing snap seat
SEAT_D = 14.2                                   # CAD seat for the Ø14 body (print the coupon first)
CB_D = 15.3                                     # flange counterbore
FINGER_TIPS = (165.0, 345.0)                    # deg; the fingers sit square to the ball load
FINGER_SPAN, FINGER_GAP, HOOK_SPAN = 90.0, 6.0, 25.0
SLOT_R0, SLOT_R1, FINGER_CUT_R = 8.4, 9.2, 6.9  # 1.3 thick finger, 0.8 slot
HOOK_R = 7.15                                   # 0.35 over the Ø15 flange
# one face of a seat: (counterbore depth, axial gap flange-to-catch, hook height past the catch; None = flush hook)
FACE_M_BED = (1.8, 0.15, None)                  # -x outer face (print bed): hook inside the deeper counterbore
FACE_M_LANE = (1.0, 0.15, 0.65)                 # -x side locates the hood: floors two bearing bodies apart (8.0)
FACE_P_LANE = (1.3, 0.3, 0.6)                   # +x side floats +-0.3 on its bearings; short hook, 0.6 to the hub
FACE_P_OUT = (1.3, 0.3, 0.8)

# ---------------- servo block, servo, pinion ----------------
# goBILDA 1805-0043-0001 (kit 3217-0001-2501), sizes read from its CAD in `Robot FTC`. Block coordinates:
# x_b = offset - 45.5, y_b = along - 144, z_b = 24 - x. Its -x_b side face bolts to the +x rail's upper flange.
BLK_A, BLK_O = 144.0, 24.0 + 21.5               # output axis: along the rail, offset from its centre line
BLK_FACE_X = 24.0                               # output face; the hub-shaft face stands 8 further toward -x
BLK_X, BLK_ALONG, BLK_OFF = (BLK_FACE_X, 36.2), (98.5, 165.5), (24.0, 67.0)
BLK_BOSS_D, BLK_BOSS_X = 14.0, (19.0, BLK_FACE_X)
BLK_SCREW_A = (104.0, 128.0, 136.0)             # side holes that land on rail flange holes (the 4th is past the rail end)
BLK_HOLE_A = BLK_SCREW_A + (160.0,)
FLG_HOLE_X = WEB_P[0] + 8.0                     # rail flange holes: 8 from the web's back face, every 8 along
SERVO_COMP = 'Hood Servo 2000-0025-0003 (placeholder)'
BLOCK_COMP = 'Servo Block 1805-0043-0001'
SERVO_CASE = ((BLK_FACE_X + 2.0, BLK_FACE_X + 42.0), (114.25, 154.25), (35.5, 55.5))    # x, along, offset
SERVO_TABS = ((BLK_X[1], BLK_X[1] + 2.6), (107.1, 161.4), (35.5, 55.5))
SERVO_TAB_HOLES = [(a, BLK_O + d) for a in (109.75, 158.25) for d in (-5.0, 5.0)]
PINION_N = 27
PINION_R = MOD * PINION_N / 2
PINION_BACK = 0.25                              # a little thinner than the ring: the block gives no centre adjustment
PINION_NAME = f'Servo pinion {PINION_N}T m{MOD:g}'
PIN_C = at(BLK_A, BLK_O)                        # (150.88, -6.49): 151.02 from the flywheel axis, (124 + 27) = 151
PINION_TH = math.atan2(PIN_C[1], PIN_C[0]) / D2R
PINION_X = (12.0, 16.0)
HUB_FACE_D, HUB_FACE_X = 32.0, (16.0, 18.75)    # hub-shaft 1910-0025-0812 face (diameter assumed: measure it)
HUB_PATTERN = [(dy, dz) for dy in (-8.0, 8.0) for dz in (-8.0, 8.0)]
PLATE_HUB_HOLE_D, PLATE_ACCESS_D = 40.0, 32.0   # +x plate round the hub, -x plate screwdriver access
OBSOLETE = ('Servo Cartridge Bracket', 'Bracket Clips')

# ---------------- plates, pin, backstop ----------------
BRG_RELIEF = 14.2
PLATE_SEAT_D = 14.1
MOTOR_HOLE_D = 39.0
TIE_HOLE_D = 5.4
GUIDE_PIN = (PIN_R * math.cos(PIN_TH * D2R), PIN_R * math.sin(PIN_TH * D2R))
GUIDE_PIN_X = (-84.8, -78.8)                    # Ø3 x 6 dowel, 1.5 into the hood groove
BACKSTOP_YZ = (FEED_BACKSTOP_Y, 135.0, -90.0, -52.0)
TABS = [(-60.0, True), (-82.0, False)]          # (z centre, hook up?)
TAB_Y, TAB_T, TAB_G, TAB_RELIEF, TAB_HOOK = (127.0, 135.0), 2.5, 1.2, 11.0, 0.6    # tabs on the bar's print bed face
RECESS_M, RECESS_P = 1.5, 1.2
RECESS_EXTRA = 0.15                             # plate recess floor behind the hook catch
PIN_BOSS_D, PIN_BOSS_H = 8.0, 1.0               # blind guide-pin hole in a boss on the -x plate

GROUNDED_V4 = ['Side Plates', 'Channels 1121', 'Screws', 'Side Bearings', 'Tie Rod + Guide Pin',
               BLOCK_COMP, SERVO_COMP, 'Motor 5203-2402-0001', 'Chain', 'Feed Bearings', 'Feed Chain', 'Feed Backstop']


# ---------------- document guard ----------------
def guard():
    if not design.attributes.itemByName('sv4', 'doc'):
        raise RuntimeError(f'active document "{app.activeDocument.name}" is not the v4 build; activate it first')


def new_doc_v4():
    global design, root
    app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    des = adsk.fusion.Design.cast(app.activeProduct)
    des.designType = adsk.fusion.DesignTypes.ParametricDesignType
    des.designIntent = adsk.fusion.DesignIntentTypes.HybridDesignIntentType
    des.attributes.add('sv4', 'doc', '1')
    design, root = des, des.rootComponent
    print('new v4 document', app.activeDocument.name, 'intent', des.designIntent)


# ---------------- helpers ----------------
def rect(s, y0, y1, z0, z1):
    poly(s, [(y0, z0), (y1, z0), (y1, z1), (y0, z1)])


def cut(comp, body, x0, x1, draw, pick=None):
    s = sketch_at(comp, x0)
    draw(s)
    ext_op(comp, s, x1 - x0, CUT, target=body, pick=pick or (lambda p: True))


def join(comp, body, x0, x1, draw, pick=None):
    s = sketch_at(comp, x0)
    draw(s)
    ext_op(comp, s, x1 - x0, JOIN, target=body, pick=pick or (lambda p: True))


def annulus(p):
    return p.profileLoops.count == 2


def span(b):
    bb = b.boundingBox
    lo, hi = bb.minPoint, bb.maxPoint
    return [(round(lo.x * 10, 2), round(hi.x * 10, 2)), (round(lo.y * 10, 2), round(hi.y * 10, 2)),
            (round(lo.z * 10, 2), round(hi.z * 10, 2))]


def expect_x(b, x0, x1, tol=0.06):
    xs = span(b)[0]
    if abs(xs[0] - x0) > tol or abs(xs[1] - x1) > tol:
        raise RuntimeError(f'{b.name}: x {xs}, expected {(x0, x1)}')
    print(f'  {b.name}: x {xs} y {span(b)[1]} z {span(b)[2]}')


def one_body(comp, n=1):
    if comp.bRepBodies.count != n:
        raise RuntimeError(f'{comp.name}: {comp.bRepBodies.count} bodies, expected {n}: {[b.name for b in comp.bRepBodies]}')


def _combine_join(comp, body, tool):
    tools = adsk.core.ObjectCollection.create()
    tools.add(tool)
    ci = comp.features.combineFeatures.createInput(body, tools)
    ci.operation = JOIN
    comp.features.combineFeatures.add(ci)


def ridge(comp, body, pts_xr, th0, th1, cy=0.0, cz=0.0):
    """Revolve an (x, r) profile from th0 to th1 (deg, from +y toward +z) about the x line through (cy, cz), join it."""
    sk = comp.sketches.add(comp.xYConstructionPlane)
    lines = sk.sketchCurves.sketchLines
    q = [sk.modelToSketchSpace(P3.create(x * CM, r * CM, 0)) for x, r in pts_xr]
    first = lines.addByTwoPoints(q[0], q[1])
    prev = first.endSketchPoint
    for p in q[2:]:
        prev = lines.addByTwoPoints(prev, p).endSketchPoint
    lines.addByTwoPoints(prev, first.startSketchPoint)
    revs = comp.features.revolveFeatures
    for sign in (1, -1):
        ri = revs.createInput(sk.profiles.item(0), comp.xConstructionAxis, NEW)
        ri.setAngleExtent(False, V.createByReal(sign * (th1 - th0) * D2R))
        f = revs.add(ri)
        nb = f.bodies.item(0)
        if nb.boundingBox.minPoint.z > -0.001:
            break
        f.deleteMe()
    else:
        raise RuntimeError('revolve would not go from +y toward +z')
    m = adsk.core.Matrix3D.create()
    m.setToRotation(th0 * D2R, adsk.core.Vector3D.create(1, 0, 0), P3.create(0, 0, 0))
    m.translation = adsk.core.Vector3D.create(0, cy * CM, cz * CM)
    coll = adsk.core.ObjectCollection.create()
    coll.add(nb)
    mi = comp.features.moveFeatures.createInput2(coll)
    mi.defineAsFreeMove(m)
    comp.features.moveFeatures.add(mi)
    _combine_join(comp, body, nb)


def prism_y(comp, body, y0, y1, pts_xz):
    """Join a prism along y (y0..y1) with the given (x, z) outline."""
    planes = comp.constructionPlanes
    for sign in (1, -1):
        pi = planes.createInput()
        pi.setByOffset(comp.xZConstructionPlane, V.createByReal(sign * y0 * CM))
        pl = planes.add(pi)
        if abs(pl.geometry.origin.y * 10 - y0) < 0.001:
            break
        pl.deleteMe()
    pl.isLightBulbOn = False
    sk = comp.sketches.add(pl)
    lines = sk.sketchCurves.sketchLines
    q = [sk.modelToSketchSpace(P3.create(x * CM, y0 * CM, z * CM)) for x, z in pts_xz]
    first = lines.addByTwoPoints(q[0], q[1])
    prev = first.endSketchPoint
    for p in q[2:]:
        prev = lines.addByTwoPoints(prev, p).endSketchPoint
    lines.addByTwoPoints(prev, first.startSketchPoint)
    n = sk.xDirection.crossProduct(sk.yDirection)
    ei = comp.features.extrudeFeatures.createInput(sk.profiles.item(0), JOIN)
    ei.setDistanceExtent(False, V.createByReal((1 if n.y > 0 else -1) * (y1 - y0) * CM))
    ei.participantBodies = [body]
    comp.features.extrudeFeatures.add(ei)


def snap_seat(comp, body, x0, x1, seat_d, face0, face1, cy=0.0, cz=0.0):
    """Snap-in bearing seat through a plate x0..x1 for two flanged bearings, flange out on each face.
    Two C-shaped fingers are slotted through the plate; each carries a hook on both faces (see FACE_*)."""
    cut(comp, body, x0, x1, lambda s: circle(s, cy, cz, seat_d))
    cut(comp, body, x0, x0 + face0[0], lambda s: circle(s, cy, cz, CB_D))
    cut(comp, body, x1 - face1[0], x1, lambda s: circle(s, cy, cz, CB_D))
    for tip in FINGER_TIPS:
        a0, a1, a2 = (tip - FINGER_SPAN) * D2R, tip * D2R, (tip + FINGER_GAP) * D2R
        pts = arc_pts(cy, cz, SLOT_R1, a0, a2, 36) + arc_pts(cy, cz, FINGER_CUT_R, a2, a1, 4) + \
            arc_pts(cy, cz, SLOT_R0, a1, a0, 36)
        cut(comp, body, x0, x1, lambda s: poly(s, pts))
    r = CB_D / 2
    for face, out, (cb, gap, h) in ((x0, -1, face0), (x1, 1, face1)):
        X = lambda d: face + out * d    # d = distance outward from this face
        if h is None:                   # flush hook inside a deep counterbore
            c = -(cb - BRG_FL_T - gap)
            prof = [(X(c), HOOK_R), (X(c), r + 0.05), (X(0), r + 0.05), (X(0), r - 0.05), (X(c + 0.1), HOOK_R)]
        else:                           # hook standing proud, its catch `gap` clear of the flange
            prof = [(X(gap), HOOK_R), (X(gap + 0.1), HOOK_R), (X(gap + h), r - 0.05), (X(gap + h), SLOT_R0),
                    (X(0), SLOT_R0), (X(0), r + 0.05), (X(gap), r + 0.05)]
        for tip in FINGER_TIPS:
            ridge(comp, body, prof, tip - HOOK_SPAN, tip, cy, cz)


# ---------------- bodies placed along the tilted rail (rail coordinates: x, along, offset) ----------------
def rail_pt(x, a, o):
    y, z = at(a, o)
    return P3.create(x * CM, y * CM, z * CM)


def t_cyl(p0, p1, d):
    return adsk.fusion.TemporaryBRepManager.get().createCylinderOrCone(rail_pt(*p0), d / 2 * CM, rail_pt(*p1), d / 2 * CM)


def t_box(xr, ar, orng):
    centre = rail_pt(sum(xr) / 2, sum(ar) / 2, sum(orng) / 2)
    obb = adsk.core.OrientedBoundingBox3D.create(
        centre, adsk.core.Vector3D.create(1, 0, 0), adsk.core.Vector3D.create(0, CH_U[0], CH_U[1]),
        (xr[1] - xr[0]) * CM, (ar[1] - ar[0]) * CM, (orng[1] - orng[0]) * CM)
    return adsk.fusion.TemporaryBRepManager.get().createBox(obb)


def t_add(a, b):
    adsk.fusion.TemporaryBRepManager.get().booleanOperation(a, b, adsk.fusion.BooleanTypes.UnionBooleanType)
    return a


def t_sub(a, b):
    adsk.fusion.TemporaryBRepManager.get().booleanOperation(a, b, adsk.fusion.BooleanTypes.DifferenceBooleanType)
    return a


def place(comp, tmps):
    """Put temporary bodies into the component through one base feature; returns them."""
    bf = comp.features.baseFeatures.add()
    bf.startEdit()
    for tmp in tmps:
        comp.bRepBodies.add(tmp, bf)
    bf.finishEdit()
    return [bf.bodies.item(i) for i in range(bf.bodies.count)]


def place_named(comp, tmp, name):
    bodies = place(comp, [tmp])
    if len(bodies) != 1:
        raise RuntimeError(f'{name}: {len(bodies)} bodies')
    bodies[0].name = name
    return bodies[0]


def chain_env(comp_name, c1, c2, xs, name):
    comp = get_comp(comp_name)
    (y1, z1), (y2, z2) = c1, c2
    ang = math.atan2(z2 - z1, y2 - y1)
    r = SPROCKET_PD / 2

    def track(rr):
        return arc_pts(y2, z2, rr, ang - math.pi / 2, ang + math.pi / 2, 24) + \
            arc_pts(y1, z1, rr, ang + math.pi / 2, ang + 3 * math.pi / 2, 24)

    s = sketch_at(comp, xs[0])
    poly(s, track(r + 4.0))
    poly(s, track(r - 4.0))
    b = ext_op(comp, s, xs[1] - xs[0], NEW, pick=annulus, name=name)
    expect_x(b, *xs)


# ---------------- builders ----------------
def build_frame_v4():
    """goBILDA 1121 channels: web holes as measured (Ø14 bores at 24, Ø4 rows at ±16 and ±8). Web slots omitted; flange
    holes only on the +x upper flange, where the servo block bolts."""
    guard()
    comp = get_comp('Channels 1121')
    for name, length, web, flg in (('goBILDA 1121-0009-0240 (-x)', CH_LEN_M, WEB_M, FLG_M),
                                   ('goBILDA 1121-0007-0192 (+x)', CH_LEN_P, WEB_P, FLG_P)):
        a0, a1 = CH_FRONT, CH_FRONT + length
        s = sketch_at(comp, web[0])
        poly(s, [at(a0, -24), at(a1, -24), at(a1, 24), at(a0, 24)])
        for d in range(8, int(length), 8):
            a = a0 + d
            holes = [(16.0, 4.0), (-16.0, 4.0)]
            holes += [(0.0, 14.0)] if d % 24 == 0 else [(8.0, 4.0), (-8.0, 4.0)]
            for o, dia in holes:
                if abs(a - TIE_A) < 0.1 and o == TIE_O:
                    dia = 5.5                                   # drill this one hole for the M5
                circle(s, *at(a, o), dia)
        body = ext_op(comp, s, web[1] - web[0], NEW, name=name)
        for o0, o1 in ((-24.0, -21.5), (21.5, 24.0)):
            join(comp, body, flg[0], flg[1], lambda s: poly(s, [at(a0, o0), at(a1, o0), at(a1, o1), at(a0, o1)]))
        if web == WEB_P:
            tools = place(comp, [t_cyl((FLG_HOLE_X, a0 + d, 21.0), (FLG_HOLE_X, a0 + d, 24.5), 4.0)
                                 for d in range(8, int(length), 8)])
            coll = adsk.core.ObjectCollection.create()
            for tool in tools:
                coll.add(tool)
            ci = comp.features.combineFeatures.createInput(body, coll)
            ci.operation = CUT
            comp.features.combineFeatures.add(ci)
        expect_x(body, min(web[0], flg[0]), max(web[1], flg[1]))
    one_body(comp, 2)


def plate_outline_v4():
    pts = [at(a, o) for a in (CH_FRONT, CH_FRONT + CH_LEN_M) for o in (-24.0, 24.0)]
    rounds = [(0.0, 0.0, 14.0), (FEED_Y, FEED_Z, 15.0), (MOTOR_C[0], MOTOR_C[1], 25.0), (TIE[0], TIE[1], 10.0),
              (GUIDE_PIN[0], GUIDE_PIN[1], 8.0), (PIN_C[0], PIN_C[1], 27.0),
              (FRONT_TIE[0], FRONT_TIE[1], 11.0)]
    for cy, cz, r in rounds:
        pts += [(cy + r * math.cos(k * math.pi / 36), cz + r * math.sin(k * math.pi / 36)) for k in range(72)]
    pts += [(115.0, -95.0), (140.0, -95.0), (140.0, -47.0)]
    return _hull([(round(y, 3), round(z, 3)) for y, z in pts])


def build_plates_v4():
    guard()
    comp = get_comp('Side Plates')
    outline = plate_outline_v4()

    def common(s):
        circle(s, 0, 0, BRG_RELIEF)                      # locates on the flywheel bearing body
        circle(s, *MOTOR_C, MOTOR_HOLE_D)
        circle(s, *TIE, TIE_HOLE_D)
        circle(s, *FRONT_TIE, TIE_HOLE_D)
        circle(s, FEED_Y, FEED_Z, PLATE_SEAT_D)

    s = sketch_at(comp, PLATE_MX[0])
    poly(s, outline)
    common(s)
    circle(s, *PIN_C, PLATE_ACCESS_D)                    # screwdriver access to the pinion screws
    pm = ext_op(comp, s, PLATE_MX[1] - PLATE_MX[0], NEW, name='Side plate -x')
    s = sketch_at(comp, PLATE_PX[0])
    poly(s, outline)
    common(s)
    circle(s, *PIN_C, PLATE_HUB_HOLE_D)                  # clears the servo hub-shaft
    pp = ext_op(comp, s, PLATE_PX[1] - PLATE_PX[0], NEW, name='Side plate +x')
    cut(comp, pp, *PLATE_PX, lambda s: poly(s, [at(MOTOR_A + 16, -7), at(MOTOR_A + 30, -7),
                                                at(MOTOR_A + 30, 7), at(MOTOR_A + 16, 7)]))     # motor lead notch
    # outward boss on +x: feed bearing
    join(comp, pp, PLATE_PX[1], FEED_BRG_P[1] - BRG_FL_T,
         lambda s: (circle(s, FEED_Y, FEED_Z, 20.0), circle(s, FEED_Y, FEED_Z, PLATE_SEAT_D)), annulus)
    # guide pin: pressed into a blind hole from the inner face
    join(comp, pm, PLATE_MX[0] - PIN_BOSS_H, PLATE_MX[0], lambda s: circle(s, *GUIDE_PIN, PIN_BOSS_D))
    cut(comp, pm, GUIDE_PIN_X[0], PLATE_MX[1], lambda s: circle(s, *GUIDE_PIN, PIN_D))
    # backstop tab slots (wide enough to pass tab plus hook), with a recess on the outer face under the channels
    ty0, ty1 = TAB_Y[0] - 0.1, TAB_Y[1] + 0.1
    for body, outer, inner, recess in ((pm, PLATE_MX[0], PLATE_MX[1], RECESS_M), (pp, PLATE_PX[1], PLATE_PX[0], RECESS_P)):
        x0, x1 = sorted((outer, inner))
        r0, r1 = sorted((outer, outer + (recess + RECESS_EXTRA) * (1 if inner > outer else -1)))
        for zc, up in TABS:
            z0, z1 = zc - TAB_T / 2, zc + TAB_T / 2
            slot_z = (z0 - 0.7, z1 + 0.1) if up else (z0 - 0.1, z1 + 0.7)
            cut(comp, body, x0, x1, lambda s: rect(s, ty0, ty1, *slot_z))
            rz = (z0 - 0.1, z1 + TAB_HOOK + 0.2) if up else (z0 - TAB_HOOK - 0.2, z1 + 0.1)
            cut(comp, body, r0, r1, lambda s: rect(s, ty0, ty1, *rz))
    # locating pegs into the channel web holes
    for body, face, out in ((pm, PLATE_MX[0], -1), (pp, PLATE_PX[1], 1)):
        x0, x1 = sorted((face, face + out * PEG_L))
        join(comp, body, x0, x1, lambda s: [circle(s, *at(a, o), PEG_D if (a, o) == PEG_TIGHT else PEG_LOOSE_D)
                                            for a, o in PEGS])
    one_body(comp, 2)
    expect_x(pm, PLATE_MX[0] - PEG_L, PLATE_MX[1])
    expect_x(pp, PLATE_PX[0], PLATE_PX[1] + PEG_L)


def hood_side_pts(r_out):
    a0, a1 = SIDE_TH[0] * D2R, SIDE_TH[1] * D2R
    return arc_pts(0, 0, HUB_R, a1, a0 + 2 * math.pi, 48) + arc_pts(0, 0, r_out, a0, a1, 60)


def build_hood_v4():
    guard()
    comp = get_comp('Hood')
    s = sketch_at(comp, SIDE_M[0])
    poly(s, hood_side_pts(SIDE_R_M))
    hood = ext_op(comp, s, SIDE_M[1] - SIDE_M[0], NEW, name='Hood (printed)')
    for c in ROLLER_C:
        join(comp, hood, *SIDE_M, lambda s: circle(s, c[0], c[1], 2 * LOBE_R_M))
    # liner with the 10 deg entry lead-in, then the +x side and ribs
    a0, a1 = LINER_TH[0] * D2R, LINER_TH[1] * D2R
    inner = []
    for i in range(61):
        t = a0 + (a1 - a0) * i / 60
        f = min(1.0, (t - a0) / (LEAD_DEG * D2R))
        f = f * f * (3 - 2 * f)
        r = (LINER_R_OUT - 0.6) + (LINER_R_IN - (LINER_R_OUT - 0.6)) * f
        inner.append((r * math.cos(t), r * math.sin(t)))
    join(comp, hood, *LANE, lambda s: poly(s, inner + arc_pts(0, 0, LINER_R_OUT, a1, a0, 60)))
    join(comp, hood, *SIDE_P, lambda s: poly(s, hood_side_pts(SIDE_R_P)))
    for x0, x1 in RIB_X:
        join(comp, hood, x0, x1, lambda s: poly(s, arc_pts(0, 0, LINER_R_OUT - 0.5, a0, a1, 48) +
                                                arc_pts(0, 0, RIB_R, a1, a0, 48)))
    for c in ROLLER_C:
        join(comp, hood, *BOSS_X_P, lambda s: circle(s, c[0], c[1], 2 * BOSS_R_P))
    # ring gear sector, one piece with the +x side
    centres = [(PINION_TH + 360.0 / SECTOR_N * k) * D2R for k in SECTOR_K]
    pts, rf, _ = gear_pts(0, 0, SECTOR_R, SECTOR_N, centres)
    half = math.pi / SECTOR_N
    t0, t1 = centres[0] - half, centres[-1] + half
    outline = [(SECTOR_R_IN * math.cos(t0), SECTOR_R_IN * math.sin(t0)), (rf * math.cos(t0), rf * math.sin(t0))]
    outline += pts + [(rf * math.cos(t1), rf * math.sin(t1))]
    outline += arc_pts(0, 0, SECTOR_R_IN, t1, t0, 24)[:-1]
    join(comp, hood, *RING_X, lambda s: poly(s, outline))
    one_body(comp)
    # guide groove on the -x face (hard stops at alpha +5 / -45)
    g0 = (PIN_TH - HOOD_LIMITS[1]) * D2R + GROOVE_END
    g1 = (PIN_TH - HOOD_LIMITS[0]) * D2R - GROOVE_END
    gpts = arc_pts(0, 0, PIN_R - GROOVE_W / 2, g0, g1, 40)
    gpts += arc_pts(PIN_R * math.cos(g1), PIN_R * math.sin(g1), GROOVE_W / 2, g1 + math.pi, g1, 8)[1:]
    gpts += arc_pts(0, 0, PIN_R + GROOVE_W / 2, g1, g0, 40)[1:]
    gpts += arc_pts(PIN_R * math.cos(g0), PIN_R * math.sin(g0), GROOVE_W / 2, g0, g0 - math.pi, 8)[1:-1]
    cut(comp, hood, SIDE_M[0], SIDE_M[0] + GROOVE_D, lambda s: poly(s, gpts),
        pick=lambda p: p.areaProperties().area * 100 < 1000)
    # roller rods: load from +x through the +x side onto the -x web; M4 head counterbored on -x
    for c in ROLLER_C:
        cut(comp, hood, ROD_X[0], SIDE_M[1], lambda s: circle(s, c[0], c[1], ROD_HOLE))
        cut(comp, hood, ROD_CB_X[1], ROD_X[0], lambda s: circle(s, c[0], c[1], M4))
        cut(comp, hood, *ROD_CB_X, lambda s: circle(s, c[0], c[1], 8.5))
        cut(comp, hood, SIDE_P[0], RING_X[1], lambda s: circle(s, c[0], c[1], ROD_HOLE))
    snap_seat(comp, hood, SIDE_M[0], SIDE_M[1], SEAT_D, FACE_M_BED, FACE_M_LANE)
    snap_seat(comp, hood, SIDE_P[0], SIDE_P[1], SEAT_D, FACE_P_LANE, FACE_P_OUT)
    one_body(comp)
    expect_x(hood, SIDE_M[0], RING_X[1])
    for spec, n in zip(BRG_HOOD, 'ABCD'):
        bearing(comp, spec, f'Bearing 1611-0514-4008 hood {n}')
    for c, n in zip(ROLLER_C, 'AB'):
        ring_body(comp, *ROLLER_X, ROLLER_D, ROLLER_BORE, f'Roller {n} (printed)', c[0], c[1])
        rod = ring_body(comp, *ROD_X, ROD_D, None, f'Rod {n} 6 mm M4 female x {ROD_X[1] - ROD_X[0]:g}', c[0], c[1])
        cut(comp, rod, ROD_X[0], ROD_X[0] + 8.0, lambda s: circle(s, c[0], c[1], 4.0))
        screw = ring_body(comp, ROD_CB_X[1] - 2.2, ROD_CB_X[1], 7.6, None, f'M4x8 roller {n}', c[0], c[1])
        join(comp, screw, ROD_CB_X[1], ROD_CB_X[1] + 8.0, lambda s: circle(s, c[0], c[1], 4.0))
    one_body(comp, 11)


def build_pinion_v4():
    """Pinion, the servo block's hub-shaft and the four screws: everything that turns with the servo."""
    guard()
    comp = get_comp('Servo Pinion')
    cy, cz = PIN_C
    pc = [(PINION_TH + 180 + 180.0 / PINION_N + 360.0 / PINION_N * k) * D2R for k in range(PINION_N)]
    pts, _, _ = gear_pts(cy, cz, PINION_R, PINION_N, pc, back=PINION_BACK)
    s = sketch_at(comp, PINION_X[0])
    poly(s, pts)
    pin = ext_op(comp, s, PINION_X[1] - PINION_X[0], NEW, name=PINION_NAME)
    holes = [(cy + dy, cz + dz) for dy, dz in HUB_PATTERN]
    cut(comp, pin, *PINION_X, lambda s: (circle(s, cy, cz, 7.0), [circle(s, y, z, M4) for y, z in holes]))
    s = sketch_at(comp, HUB_FACE_X[0])
    circle(s, cy, cz, HUB_FACE_D)
    for y, z in holes:
        circle(s, y, z, 4.0)
    hub = ext_op(comp, s, HUB_FACE_X[1] - HUB_FACE_X[0], NEW, name='Hub-shaft 1910-0025-0812')
    join(comp, hub, HUB_FACE_X[1], SERVO_CASE[0][0], lambda s: circle(s, cy, cz, 8.0))
    for k, (y, z) in enumerate(holes, 1):
        b = ring_body(comp, PINION_X[0] - 2.2, PINION_X[0], 7.6, None, f'M4x8 pinion {k}', y, z)
        join(comp, b, PINION_X[0], PINION_X[0] + 8.0, lambda s: circle(s, y, z, 4.0))
    one_body(comp, 6)
    expect_x(pin, *PINION_X)


def build_servo_v4():
    guard()
    comp = get_comp(SERVO_COMP)
    body = t_add(t_box(*SERVO_CASE), t_box(*SERVO_TABS))
    for a, o in SERVO_TAB_HOLES:
        t_sub(body, t_cyl((SERVO_TABS[0][0], a, o), (SERVO_TABS[0][1], a, o), 4.0))
    place_named(comp, body, 'Servo 2000-0025-0003 (placeholder)')


def build_block_v4():
    """Servo block envelope with the holes that matter; its side face sits on the +x rail's upper flange."""
    guard()
    comp = get_comp(BLOCK_COMP)
    body = t_box(BLK_X, BLK_ALONG, BLK_OFF)
    t_add(body, t_cyl((BLK_BOSS_X[0], BLK_A, BLK_O), (BLK_BOSS_X[1], BLK_A, BLK_O), BLK_BOSS_D))
    t_sub(body, t_box((SERVO_CASE[0][0], BLK_X[1]), SERVO_CASE[1], SERVO_CASE[2]))            # servo pocket
    t_sub(body, t_cyl((BLK_BOSS_X[0], BLK_A, BLK_O), (SERVO_CASE[0][0], BLK_A, BLK_O), 8.0))  # hub-shaft bore
    for a in BLK_HOLE_A:
        t_sub(body, t_cyl((FLG_HOLE_X, a, BLK_OFF[0]), (FLG_HOLE_X, a, BLK_OFF[0] + 8.0), 4.0))
    for a, o in SERVO_TAB_HOLES:
        t_sub(body, t_cyl((BLK_X[1] - 6.0, a, o), (BLK_X[1], a, o), 4.0))
    place_named(comp, body, 'Servo block 1805-0043-0001 (envelope)')


def build_drive_v4():
    guard()
    my, mz = MOTOR_C
    comp = get_comp('Motor 5203-2402-0001')
    m = ring_body(comp, *MOTOR_X, MOTOR_D, None, '5203-2402-0001 (107.5 long)', my, mz)
    cut(comp, m, MOTOR_X[0], MOTOR_X[0] + 10.0,
        lambda s: [circle(s, *at(MOTOR_A + da, do), 4.1) for da in (-8, 8) for do in (-8, 8)])
    expect_x(m, *MOTOR_X)
    comp = get_comp('Motor Rotor')
    ring_body(comp, MOTOR_X[0] - MOTOR_SHAFT, MOTOR_X[0], 8.0, None, '5203 output shaft (23.5)', my, mz)
    ring_body(comp, *MOTOR_SPACER, SPACER_D, 8.2, f'Spacer {MOTOR_SPACER[1] - MOTOR_SPACER[0]:g} mm motor (printed)', my, mz)
    sprocket_at(comp, 'Sprocket 3302-4008-0014 (motor)', SPR_PLATE, SPR_HUB, my, mz)
    chain_env('Chain', (0.0, 0.0), MOTOR_C, CHAIN_ENV, f'Chain {LINKS} links 8 mm pitch')


def build_flywheel_v4():
    guard()
    comp = get_comp('Flywheel')
    shaft = ring_body(comp, *SHAFT_X, 8.0, None, f'Shaft 8mm REX {SHAFT_X[1] - SHAFT_X[0]:g} mm')
    expect_x(shaft, *SHAFT_X)
    ring_body(comp, *WHEEL_A, 96.0, WHEEL_BORE, 'Rhino 3614-0014-0096 A')
    ring_body(comp, *WHEEL_B, 96.0, WHEEL_BORE, 'Rhino 3614-0014-0096 B')
    ring_body(comp, *HUB_X, HUB_D, 8.0, 'Sonic hub 1309-0016-4008')
    sl = ring_body(comp, *SLEEVE_NOSE, SPACER_D, 8.2, 'Wheel sleeve (printed)')
    add_ring(comp, sl, SLEEVE_BODY[0], SLEEVE_BODY[1], SLEEVE_D, 8.2)
    expect_x(sl, SLEEVE_NOSE[0], SLEEVE_BODY[1])
    for x0, x1 in SPACERS:
        ring_body(comp, x0, x1, SPACER_D, 8.2, f'Spacer {x1 - x0:g} mm (printed)')
    for x0, x1 in ECLIPS:
        ring_body(comp, x0, x1, 11.8, 8.0, 'E-clip 2106 8mm REX')
    sprocket_at(comp, 'Sprocket 3302-4008-0014 (flywheel)', SPR_PLATE, SPR_HUB)
    sprocket_at(comp, 'Sprocket 3302-4008-0014 (feed drive)', FEED_SPR_PLATE, FEED_SPR_HUB)
    side = get_comp('Side Bearings')
    bearing(side, BRG_SIDE_M, 'Bearing 1611-0514-4008 side -x')
    bearing(side, BRG_SIDE_P, 'Bearing 1611-0514-4008 side +x')


def build_feed_wheel_v4():
    guard()
    fy, fz = FEED_Y, FEED_Z
    comp = get_comp('Feed Wheel')
    shaft = ring_body(comp, *FEED_SHAFT_X, 8.0, None,
                      f'Shaft 8mm REX feed {FEED_SHAFT_X[1] - FEED_SHAFT_X[0]:g} mm', fy, fz)
    rex_flats(comp, shaft, FEED_SHAFT_X[0], FEED_SHAFT_X[1], fy, fz)
    expect_x(shaft, *FEED_SHAFT_X)
    for i, (x0, x1) in enumerate(FEED_WHEELS):
        ring_body(comp, x0, x1, GECKO_D, 8.0, f'Gecko 3613-4008-0032 {i + 1}', fy, fz)
    for x0, x1 in FEED_SPACERS:
        ring_body(comp, x0, x1, SPACER_D, 8.2, f'Spacer {x1 - x0:g} mm feed (printed)', fy, fz)
    for x0, x1 in FEED_ECLIPS:
        ring_body(comp, x0, x1, 11.8, 8.0, 'E-clip 2106 8mm REX feed', fy, fz)
    sprocket_at(comp, 'Sprocket 3302-4008-0014 (feed)', FEED_SPR_PLATE, FEED_SPR_HUB, fy, fz)
    bc = get_comp('Feed Bearings')
    bearing_at(bc, FEED_BRG_M, 'Bearing 1611-0514-4008 feed -x', fy, fz)
    bearing_at(bc, FEED_BRG_P, 'Bearing 1611-0514-4008 feed +x', fy, fz)
    chain_env('Feed Chain', (0.0, 0.0), (fy, fz), FEED_CHAIN_ENV, 'Chain 32 links 8 mm pitch (feed)')


def bearing_at(comp, spec, name, y, z):
    x0, x1, fl0 = spec
    if fl0:
        b = ring_body(comp, x0, x0 + BRG_FL_T, BRG_FL_D, 8.0, name, y, z)
        add_ring(comp, b, x0 + BRG_FL_T, x1, BRG_OD, 8.0, y, z)
    else:
        b = ring_body(comp, x0, x1 - BRG_FL_T, BRG_OD, 8.0, name, y, z)
        add_ring(comp, b, x1 - BRG_FL_T, x1, BRG_FL_D, 8.0, y, z)
    return b


def build_backstop_v4():
    guard()
    comp = get_comp('Feed Backstop')
    x0, x1 = PLATE_MX[1], PLATE_PX[0]
    y0, y1, z0, z1 = BACKSTOP_YZ
    c = BACKSTOP_CHAMFER
    s = sketch_at(comp, x0)
    poly(s, [(y0, z0 + c), (y0 + c, z0), (y1, z0), (y1, z1), (y0, z1)])
    bar = ext_op(comp, s, x1 - x0, NEW, name='Feed backstop (printed)')
    ty0, ty1 = TAB_Y
    for zc, up in TABS:
        tz0, tz1 = zc - TAB_T / 2, zc + TAB_T / 2
        for end, out, plate_t, recess in ((x0, -1, PLATE_MX[1] - PLATE_MX[0], RECESS_M),
                                          (x1, 1, PLATE_PX[1] - PLATE_PX[0], RECESS_P)):
            a, b = sorted((end - out * TAB_RELIEF, end))                 # free the tab inside the bar
            cut(comp, bar, a, b, lambda s: (rect(s, ty0 - TAB_G, ty1 + TAB_G, tz0 - TAB_G, tz1 + TAB_G),
                                            rect(s, ty0, ty1, tz0, tz1)), annulus)
            tip = end + out * plate_t
            a, b = sorted((end, tip))
            join(comp, bar, a, b, lambda s: rect(s, ty0, ty1, tz0, tz1))
            catch = tip - out * recess
            zb, sg = (tz1, 1) if up else (tz0, -1)
            prism_y(comp, bar, ty0, ty1, [(catch, zb - sg * 0.05), (catch, zb + sg * TAB_HOOK),
                                          (tip, zb + sg * 0.1), (tip, zb - sg * 0.05)])
    one_body(comp)
    expect_x(bar, PLATE_MX[0], PLATE_PX[1])


def build_tie_v4():
    guard()
    comp = get_comp('Tie Rod + Guide Pin')
    for label, (ty, tz) in (('rear', TIE), ('front', FRONT_TIE)):
        rod = hex_post(comp, ty, tz, PLATE_MX[1], PLATE_PX[0],
                       f'M5 hex standoff {label} 12 AF x {PLATE_PX[0] - PLATE_MX[1]:g}', rot=math.atan2(-tz, -ty))
        expect_x(rod, PLATE_MX[1], PLATE_PX[0])
    cyl(comp, GUIDE_PIN[0], GUIDE_PIN[1], *GUIDE_PIN_X, PIN_D, 'Guide pin (dowel 3x6)')


def build_screws_v4():
    guard()
    comp = get_comp('Screws')
    ty, tz = TIE
    for side, head, shank in (('-x', (WEB_M[0] - 2.75, WEB_M[0]), (WEB_M[0], WEB_M[0] + 12.0)),
                              ('+x', (WEB_P[1], WEB_P[1] + 2.75), (WEB_P[1] - 12.0, WEB_P[1]))):
        b = ring_body(comp, *head, 9.5, None, f'M5x12 tie rod {side}', ty, tz)
        join(comp, b, *shank, lambda s: circle(s, ty, tz, 5.0))
    fy, fz = FRONT_TIE                              # front rod: head and washer sit straight on the printed plate
    for side, face, out in (('-x', PLATE_MX[0], -1), ('+x', PLATE_PX[1], 1)):
        b = ring_body(comp, *sorted((face, face + out * 1.0)), 10.0, None, f'M5x10 + washer front rod {side}', fy, fz)
        join(comp, b, *sorted((face + out * 1.0, face + out * 3.75)), lambda s: circle(s, fy, fz, 9.5))
        join(comp, b, *sorted((face + out * 1.0, face - out * 9.0)), lambda s: circle(s, fy, fz, 5.0))
    k = 0
    for da in (-8, 8):
        for do in (-8, 8):
            k += 1
            c = at(MOTOR_A + da, do)
            b = ring_body(comp, WEB_M[0] - 2.2, WEB_M[0], 7.6, None, f'M4x8 motor {k}', c[0], c[1])
            join(comp, b, WEB_M[0], WEB_M[0] + 8.0, lambda s: circle(s, c[0], c[1], 4.0))
    for k, a in enumerate(BLK_SCREW_A, 1):          # servo block: from inside the U, through the flange
        t = t_cyl((FLG_HOLE_X, a, 21.5 - 2.2), (FLG_HOLE_X, a, 21.5), 7.6)
        t_add(t, t_cyl((FLG_HOLE_X, a, 21.5), (FLG_HOLE_X, a, 29.5), 4.0))
        place_named(comp, t, f'M4x8 servo block {k}')
    x = SERVO_TABS[0][1]
    for k, (a, o) in enumerate(SERVO_TAB_HOLES, 1):
        t = t_cyl((x, a, o), (x + 1.0, a, o), 7.6)
        t_add(t, t_cyl((x - 8.0, a, o), (x, a, o), 4.0))
        place_named(comp, t, f'M4x8 servo tab {k}')


def build_coupons_v4():
    """Print these first. Seats: CAD 14.0 / 14.2 / 14.4. Hook gaps: 0.05 / 0.30 at seat 14.2 (0.15 is on the seat
    coupon). Roller bores: 6.8 / 7.0 / 7.2. One, two or three dots mark smallest to largest. Plus two spare spacers
    for setting end float. Parked away from the shooter and hidden."""
    guard()
    comp = get_comp('Test Coupons')
    x0, x1 = SIDE_M

    def dots(body, cy, z, n):
        cut(comp, body, x1 - 1.0, x1, lambda s: [circle(s, cy - 3.0 * (n - 1) + 6.0 * k, z, 2.0) for k in range(n)])

    s = sketch_at(comp, x0)
    rect(s, 270.0, 360.0, -15.0, 15.0)
    b = ext_op(comp, s, x1 - x0, NEW, name='Coupon bearing seats (printed)')
    for i, d in enumerate((14.0, 14.2, 14.4)):
        cy = 285.0 + 30.0 * i
        snap_seat(comp, b, x0, x1, d, FACE_M_BED, FACE_M_LANE, cy, 0.0)
        dots(b, cy, 12.5, i + 1)
    s = sketch_at(comp, x0)
    rect(s, 270.0, 330.0, 25.0, 55.0)
    g = ext_op(comp, s, x1 - x0, NEW, name='Coupon hook gaps (printed)')
    for i, gap in enumerate((0.05, 0.30)):
        cy = 285.0 + 30.0 * i
        snap_seat(comp, g, x0, x1, SEAT_D, (FACE_M_BED[0], gap, None), (FACE_M_LANE[0], gap, 0.8 - gap), cy, 40.0)
        dots(g, cy, 52.5, i + 1)
    s = sketch_at(comp, x0)
    rect(s, 270.0, 330.0, -52.0, -32.0)
    for i, d in enumerate((6.8, 7.0, 7.2)):
        circle(s, 280.0 + 20.0 * i, -44.0, d)
        for k in range(i + 1):
            circle(s, 276.0 + 20.0 * i + 4.0 * k, -35.0, 2.0)
    ext_op(comp, s, 12.0, NEW, name='Coupon roller bores (printed)')
    ring_body(comp, 0.0, 1.3, SPACER_D, 8.2, 'Spacer 1.3 mm spare (printed)', 345.0, -42.0)
    ring_body(comp, 0.0, 4.2, SPACER_D, 8.2, 'Spacer 4.2 mm spare (printed)', 365.0, -42.0)
    one_body(comp, 5)
    occ_by_name('Test Coupons').isLightBulbOn = False


BUILD_ORDER = ['build_frame_v4', 'build_plates_v4', 'build_flywheel_v4', 'build_feed_wheel_v4', 'build_drive_v4',
               'build_hood_v4', 'build_pinion_v4', 'build_servo_v4', 'build_block_v4', 'build_backstop_v4',
               'build_tie_v4', 'build_screws_v4', 'build_coupons_v4']


def build_all_v4():
    guard()
    _cleanup_motion()
    for n in OBSOLETE:
        o = occ_by_name(n)
        if o:
            o.deleteMe()
    for n in BUILD_ORDER:
        globals()[n]()


# ---------------- motion ----------------
def build_motion_v4():
    guard()
    _cleanup_motion()
    plates = occ_by_name('Side Plates')
    for n in GROUNDED_V4:
        occ_by_name(n).isGrounded = True
    fly, hood = occ_by_name('Flywheel'), occ_by_name('Hood')
    _revolute(J_FLY, fly, plates, _circ_edge(fly, 4.0, SHAFT_X[1]))
    _revolute(J_HOOD, hood, plates, _circ_edge(hood, 4.0, BRG_HOOD[3][1]))     # the seat itself is split by the fingers
    pin = occ_by_name('Servo Pinion')
    _revolute(J_PIN, pin, plates, _circ_edge(pin, 3.5, PINION_X[0]))
    mot = occ_by_name('Motor Rotor')
    _revolute(J_MOT, mot, plates, _circ_edge(mot, 4.0, MOTOR_X[0] - MOTOR_SHAFT))
    feed = occ_by_name('Feed Wheel')
    _revolute(J_FEED, feed, plates, _circ_edge(feed, SPACER_D / 2, FEED_SPACERS[-1][1]))
    build_links()
    link('SV2 feed chain 1:1', J_FLY, '360 deg', J_FEED, '360 deg', False)
    print('motion ok')


COLORS_V4 = {
    'Side Plates': (70, 72, 82), 'Channels 1121': (185, 188, 196), 'Screws': (40, 40, 44),
    'Side Bearings': (190, 190, 196), 'Feed Bearings': (190, 190, 196), 'Tie Rod + Guide Pin': (205, 165, 70),
    BLOCK_COMP: (150, 80, 215), SERVO_COMP: (28, 28, 32), 'Servo Pinion': (230, 45, 45),
    'Motor 5203-2402-0001': (30, 175, 175), 'Motor Rotor': (160, 160, 168), 'Chain': (45, 45, 50),
    'Feed Chain': (45, 45, 50), 'Feed Backstop': (40, 110, 230), 'Flywheel': (40, 175, 85),
    'Feed Wheel': (40, 175, 85), 'Hood': (245, 130, 30), 'Test Coupons': (250, 215, 40),
}


def apply_colors_v4():
    guard()
    steel = _appearance('SV4 steel', (190, 190, 196))
    for name, rgb in COLORS_V4.items():
        o = occ_by_name(name)
        if not o:
            print('missing', name)
            continue
        o.appearance = _appearance('SV4 ' + name, rgb)
        if name in ('Flywheel', 'Feed Wheel', 'Hood', 'Servo Pinion'):
            for b in o.component.bRepBodies:
                if b.name.startswith(('Shaft', 'Sprocket', 'E-clip', 'Bearing', 'Rod', 'M4', 'Sonic', 'Hub-shaft')):
                    b.appearance = steel
    print('colours applied')


# ---------------- checks ----------------
def _tbm():
    return adsk.fusion.TemporaryBRepManager.get()


def _vol(a, b):
    tbm = _tbm()
    ta, tb = tbm.copy(a), tbm.copy(b)
    tbm.booleanOperation(ta, tb, adsk.fusion.BooleanTypes.IntersectionBooleanType)
    return ta.volume * 1000 if ta else 0.0       # mm3


def _rot_x(body, deg, cy=0.0, cz=0.0):
    tbm = _tbm()
    t = tbm.copy(body)
    m = adsk.core.Matrix3D.create()
    m.setToRotation(deg * D2R, adsk.core.Vector3D.create(1, 0, 0), P3.create(0, cy * CM, cz * CM))
    tbm.transform(t, m)
    return t


def check_static_v4():
    allb = _bodies()
    out = []
    for i in range(len(allb)):
        for j in range(i + 1, len(allb)):
            (ca, a), (cb, b) = allb[i], allb[j]
            if not a.boundingBox.intersects(b.boundingBox):
                continue
            v = _vol(a, b)
            if v > 0.01:
                out.append(f'{ca}/{a.name}  x  {cb}/{b.name}: {v:.2f} mm3')
    print(f'{len(allb)} bodies')
    print('\n'.join(out) if out else 'no clashes')


def sweep_v4(step=5, limit=3.0):
    """Hood through alpha -45..+5 against everything else: overlaps, and the closest approach per pair under `limit` mm."""
    mm = app.measureManager
    allb = _bodies()
    hood = [b for c, b in allb if c == 'Hood']
    other = [(c, b) for c, b in allb if c != 'Hood']
    hits, near = [], {}
    for al in range(int(HOOD_LIMITS[0]), int(HOOD_LIMITS[1]) + 1, step):
        for hb in hood:
            t = _rot_x(hb, al)
            tb = t.boundingBox.copy()
            tb.expand(P3.create(tb.minPoint.x - limit / 10, tb.minPoint.y - limit / 10, tb.minPoint.z - limit / 10))
            tb.expand(P3.create(tb.maxPoint.x + limit / 10, tb.maxPoint.y + limit / 10, tb.maxPoint.z + limit / 10))
            for c, f in other:
                if not tb.intersects(f.boundingBox):
                    continue
                if f.name != PINION_NAME:                # the gear mesh has its own check
                    v = _vol(t, f)
                    if v > 0.01:
                        hits.append(f'alpha {al}: {hb.name} x {f.name}: {v:.2f} mm3')
                d = mm.measureMinimumDistance(t, f).value * 10
                key = (hb.name, f.name)
                if d < limit and d < near.get(key, (1e9, 0))[0]:
                    near[key] = (d, al)
    print('overlaps:', '\n'.join(hits) if hits else 'none')
    print(f'closest approaches under {limit} mm:')
    for (h, f), (d, al) in sorted(near.items(), key=lambda kv: kv[1][0]):
        print(f'  {d:5.2f} at alpha {al:3d}: {h} x {f}')


def mesh_v4(step=1):
    """Ring gear against the pinion, pinion geared at -124/27 x hood angle. Second column: pinion half a tooth off,
    which must overlap if the check can see the teeth at all."""
    hood = [b for b in occ_by_name('Hood').bRepBodies if b.name in ('Hood (printed)', 'Hood body (printed)')][0]
    pin = occ_by_name('Servo Pinion').bRepBodies.itemByName(PINION_NAME)
    worst, probe = 0.0, 1e9
    for al in range(int(HOOD_LIMITS[0]), int(HOOD_LIMITS[1]) + 1, step):
        t = _rot_x(hood, al)
        beta = -al * SECTOR_N / PINION_N
        v = _vol(t, _rot_x(pin, beta, *PIN_C))
        w = _vol(t, _rot_x(pin, beta + 180.0 / PINION_N, *PIN_C))
        worst, probe = max(worst, v), min(probe, w)
        if v > 0.01 or al % 10 == 0:
            print(f'  alpha {al:3d}: meshed {v:.3f} mm3, half tooth off {w:.2f} mm3')
    print(f'worst meshed overlap {worst:.3f} mm3; smallest half-tooth-off overlap {probe:.2f} mm3')


def contacts_v4():
    contacts_v3()


def ball_v4():
    """Ball along the shot path at several hood angles. Fixed parts must be clear; the hood may only touch it
    outside r 115.9 (liner), rollers outside r 115.55 (they sit 0.5 further out once the ball loads them)."""
    tbm = _tbm()
    allb = _bodies()
    fixed = [b for c, b in allb if c not in ('Hood', 'Flywheel')]
    hood = [b for c, b in allb if c == 'Hood']
    R, rc = BALL_D / 20, (WHEEL_R + LINER_R_IN) / 20
    hits = {}
    core = tbm.createCylinderOrCone(P3.create(-20, 0, 0), 11.59, P3.create(20, 0, 0), 11.59)
    r_roll = (ROLLER_R - ROLLER_D / 2 - 0.05) / 10
    roll = tbm.createCylinderOrCone(P3.create(-20, 0, 0), r_roll, P3.create(20, 0, 0), r_roll)
    for al in (-45, -30, -15, 0, 5):
        ti, to = math.radians(LINER_TH[0] + al), math.radians(ROLLER_TH[1] + al)
        pts = [(rc * math.cos(ti + (to - ti) * i / 12), rc * math.sin(ti + (to - ti) * i / 12)) for i in range(13)]
        ey, ez = pts[-1]
        dy, dz = -math.sin(to), math.cos(to)
        pts += [(ey + dy * 2.5 * s, ez + dz * 2.5 * s) for s in range(1, 11)]
        for (y, z) in pts:
            sph = tbm.createSphere(P3.create(LANE_C / 10, y, z), R)
            for b in fixed:
                v = _vol(sph, b)
                if v > 0.01:
                    hits[(al, b.name)] = max(hits.get((al, b.name), 0), round(v, 1))
            inner, inner_r = tbm.copy(sph), tbm.copy(sph)
            tbm.booleanOperation(inner, tbm.copy(core), adsk.fusion.BooleanTypes.IntersectionBooleanType)
            tbm.booleanOperation(inner_r, tbm.copy(roll), adsk.fusion.BooleanTypes.IntersectionBooleanType)
            for b in hood:
                v = _vol(inner_r if b.name.startswith('Roller') else inner, b)
                if v > 0.01:
                    hits[(al, 'HOOD ' + b.name)] = max(hits.get((al, 'HOOD ' + b.name), 0), round(v, 1))
    print('ball along the shot path:', hits if hits else 'clear')


def ball_feed_v4():
    tbm = _tbm()
    fixed = [(c, b) for c, b in _bodies() if c not in ('Hood', 'Flywheel')]
    hits = {}
    for i in range(39):
        z = -110.0 + 2.5 * i
        sph = tbm.createSphere(P3.create(LANE_C / 10, COL_Y / 10, z / 10), (BALL_D - 0.2) / 20)
        for c, b in fixed:
            if _vol(sph, b) > 0.01:
                hits.setdefault(b.name, []).append(round(z))
    print('ball up the feed column hits:', {k: (min(v), max(v)) for k, v in hits.items()} if hits else 'none')


def report_v4():
    for o in root.occurrences:
        print(f'[{o.component.name}]')
        for b in o.bRepBodies:
            s = span(b)
            print(f'  {b.name}: x {s[0]} ({s[0][1] - s[0][0]:.2f})  y {s[1]}  z {s[2]}  vol {b.volume:.2f} cm3')


# ---------------- export ----------------
# (component, body, file) -> orientation for printing is applied afterwards by orient_v4.py
PRINTS = [('Hood', 'Hood (printed)', 'hood.stl'), ('Hood', 'Roller A (printed)', 'roller-x2.stl'),
          ('Side Plates', 'Side plate -x', 'side-plate-minus-x.stl'), ('Side Plates', 'Side plate +x', 'side-plate-plus-x.stl'),
          ('Feed Backstop', 'Feed backstop (printed)', 'feed-backstop.stl'),
          ('Servo Pinion', PINION_NAME, 'servo-pinion-27T-m2.stl'), ('Flywheel', 'Wheel sleeve (printed)', 'wheel-sleeve.stl'),
          ('Test Coupons', 'Coupon bearing seats (printed)', 'coupon-bearing-seats.stl'),
          ('Test Coupons', 'Coupon hook gaps (printed)', 'coupon-hook-gaps.stl'),
          ('Test Coupons', 'Coupon roller bores (printed)', 'coupon-roller-bores.stl'),
          ('Test Coupons', 'Spacer 1.3 mm spare (printed)', 'spacer-1p3mm-spare.stl'),
          ('Test Coupons', 'Spacer 4.2 mm spare (printed)', 'spacer-4p2mm-spare.stl')]


def export_v4(folder=V4_DIR + r'\print-v4'):
    guard()
    import os
    os.makedirs(folder, exist_ok=True)
    em = design.exportManager
    jobs = list(PRINTS)
    for comp_name in ('Flywheel', 'Motor Rotor', 'Feed Wheel'):
        for b in occ_by_name(comp_name).component.bRepBodies:
            if b.name.startswith('Spacer'):
                mm_len = b.name.split()[1].replace('.', 'p')
                jobs.append((comp_name, b.name, f'spacer-{mm_len}mm.stl'))
    for comp_name, body_name, fn in jobs:
        bodies = occ_by_name(comp_name).component.bRepBodies
        b = bodies.item(0) if body_name is None else bodies.itemByName(body_name)
        o = em.createSTLExportOptions(b, folder + '\\' + fn)
        o.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementHigh
        o.isBinaryFormat = True
        em.execute(o)
        print(fn)
