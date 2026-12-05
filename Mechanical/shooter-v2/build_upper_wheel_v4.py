# shooter v4: geared upper wheel for topspin (replaces the two idle rollers). No second motor.
#   - Ø48 wheel at r 140 / 70 deg pinches the ball against the flywheel (3 mm squeeze kept).
#   - Power comes off the flywheel shaft through a spur train outboard of everything on the -x side:
#       42T driver (flywheel shaft) -> 33T idler -> 33T idler -> 14T on the wheel shaft, module 1.5, 8 wide.
#     Three meshes, so the wheel turns opposite to the flywheel; 42/14 = 3.0, so its rim runs 3 x 24/48 = 1.5x
#     the flywheel rim (k = 1.5, spin ratio (k-1)/(k+1) = 0.2 topspin).
#   - The gear plate rides on a bearing on the flywheel shaft (the hood pivot axis) and on a bearing on the
#     wheel shaft, and an M5 hex standoff ties it to the hood's -x ear. Plate, idlers and wheel all turn with
#     the hood, so the idlers just roll round the driver as the hood moves: centre distances never change.
#   - Root component 'Upper Gear Drive' holds what spins on the flywheel axis (driver, spacers, e-clip and the
#     shaft extension: the flywheel shaft becomes 169 long, -142..27). The hood child 'Upper Wheel' holds the rest.
#
# In Fusion:  g = {}; exec(open(r'...\build_upper_wheel_v4.py', encoding='utf-8').read(), g)
#             g['build_upper_wheel_v4']()       # builds; hides the idle rollers, rods, their screws and the old -x e-clip
#             g['check_upper_wheel_v4']()       # clashes, gear mesh, hood sweep vs fixed parts, ball path
#             g['remove_upper_wheel_v4']()      # undo: deletes the new parts, shows the hidden ones again
# Frame as build_v4.py: x = flywheel shaft, (y, z) from the flywheel axis, +z up, mm.
import math

try:
    import adsk.core, adsk.fusion
    exec(open(r'C:\Users\Adamh\OneDrive\Desktop\FTC-Robot\Mechanical\shooter-v2\build_v4.py').read(), globals())
except ImportError:                              # plain Python: layout numbers only (python build_upper_wheel_v4.py)
    D2R = math.pi / 180

UW_COMP, GD_COMP, OLD_DRIVE = 'Upper Wheel', 'Upper Gear Drive', 'Upper Drive'


def polar(r, t):
    return (r * math.cos(t * D2R), r * math.sin(t * D2R))


def _inter(c0, r0, c1, r1, pick=0):
    """Intersection of two circles in (y, z); pick 0 = left of c0->c1."""
    dy, dz = c1[0] - c0[0], c1[1] - c0[1]
    d = math.hypot(dy, dz)
    a = (r0 * r0 - r1 * r1 + d * d) / (2 * d)
    h = math.sqrt(r0 * r0 - a * a)
    py, pz = c0[0] + a * dy / d, c0[1] + a * dz / d
    s = 1 if pick == 0 else -1
    return (py - s * h * dz / d, pz + s * h * dy / d)


# ---------------- wheel (unchanged position) ----------------
UW_D = 48.0                                     # tyre diameter
UW_R, UW_TH = 140.0, 70.0                       # centre: liner radius 116.1 + 24 (3 mm squeeze kept)
UW_C = polar(UW_R, UW_TH)
UW_TYRE = (-42.0, -22.0)                        # on the lane centre (-32), between the hood ribs (-49 / -15)
UW_DISCS = [(-47.0, -42.0), (-22.0, -17.0)]     # steel inertia discs, Ø46 so only the tyre touches the ball
UW_DISC_D = 46.0

# ---------------- gear train ----------------
GM, GFACE = 1.5, 8.0                            # module, face width
GEAR_X = (-132.0, -124.0)                       # gear plane: 0.9 past the end of the old flywheel shaft (-125)
                                                # and the feed shaft; the feed sprocket hub ends at -122.9
GN = {'driver': 42, 'idler A': 33, 'idler B': 33, 'wheel': 14}
BACKLASH = 0.1                                  # taken off each flank at the pitch circle
PLATE_X = (-139.5, -133.5)                      # 6 thick, 1.5 off the gears
PLATE_BRG = (-140.5, -135.5, True)              # 1611-0514-4008, flange on the outer face
PLATE_SP = (-135.5, -132.0)                     # bearing inner race to gear, on both axes
SHAFT_ECLIP = (-141.2, -140.5)
FLY_EXT = (-142.0, -125.0)                      # flywheel shaft extension (cut the shaft 169 instead of 152)
FLY_SP = (-124.0, -122.9)                       # driver to the feed sprocket hub, in place of the old e-clip
IDLER_ANG = 73.0                                # idler A on the driver, deg
PIN_X = (PLATE_X[0], -123.3)                    # Ø8 steel pin pressed in the plate, cantilevered
PIN_ECLIP = (-124.0, -123.3)
IDLER_WASHER = (PLATE_X[1], GEAR_X[0])
STANDOFF_C = polar(150.0, 80.0)                 # M5 hex standoff 12 A/F, plate to ear
STANDOFF_X = (PLATE_X[1], -80.3)                # 53.2 long
STANDOFF_AF = 12.0


def rp(n):
    return GM * n / 2


def ra(n):
    return GM * (n / 2 + 1)


def rf(n):
    return GM * (n / 2 - 1.25)


G_C = {'driver': (0.0, 0.0), 'wheel': UW_C}
G_C['idler A'] = polar(rp(GN['driver']) + rp(GN['idler A']), IDLER_ANG)
G_C['idler B'] = _inter(G_C['idler A'], rp(GN['idler A']) + rp(GN['idler B']),
                        G_C['wheel'], rp(GN['idler B']) + rp(GN['wheel']), pick=0)
MESHES = [('driver', 'idler A'), ('idler A', 'idler B'), ('idler B', 'wheel')]
RATIO = GN['driver'] / GN['wheel']
K = RATIO * (UW_D / 2) / 48.0


def _phases():
    """Tooth-centre angle of tooth 0 on each gear so every pair meshes (tooth into gap at the pitch point)."""
    ph = {'driver': 0.0}
    for a, b in MESHES:
        (ay, az), (by, bz) = G_C[a], G_C[b]
        th = math.atan2(bz - az, by - ay)
        pa = 2 * math.pi / GN[a]
        da = ((th - ph[a] + pa / 2) % pa) - pa / 2          # line angle minus a's nearest tooth centre
        gap_b = th + math.pi + (rp(GN[a]) / rp(GN[b])) * da  # a's tooth sits da behind the line (CCW), so b's
                                                             # gap sits the same arc ahead on b's own CCW sense
        ph[b] = gap_b + math.pi / GN[b]
    return ph


G_PH = _phases()

# ---------------- wheel shaft stack (8 mm REX, -142..18 = 160 long) ----------------
UW_SHAFT = (FLY_EXT[0], 18.0)
UW_BRG = [PLATE_BRG, (-81.3, -76.3, True), (11.5, 16.5, False)]  # gear plate, -x ear, +x lobe; flanges outside
UW_SPACERS = [PLATE_SP, (GEAR_X[1], -81.3), (-76.3, -47.0), (-17.0, 11.5)]
UW_ECLIPS = [SHAFT_ECLIP, (16.5, 17.2)]

EAR_X, LOBE_X = (-80.3, -69.5), (5.5, 15.5)
ROOT = (115.0, 68.0, 84.0)                       # ear/lobe root arc on the hood wall: r, from, to (deg);
                                                 # starts past the guide groove (r 110, t 15..65 on the -x wall)
SCREW_CB = (9.0, 5.2)                            # M5 head counterbore in the ear's lane face (Ø, depth)
HIDE = ('Roller', 'Rod ', 'M4x8 roller')


def layout():
    lines = [f'ratio {RATIO:.2f}, k {K:.2f}, spin ratio {(K - 1) / (K + 1):.2f}']
    for n, (y, z) in G_C.items():
        lines.append(f'{n:8s} {GN[n]:2d}T  ({y:7.2f}, {z:7.2f})  r {math.hypot(y, z):6.2f} at '
                     f'{math.degrees(math.atan2(z, y)):5.1f} deg  pitch Ø{2 * rp(GN[n]):.1f} tip Ø{2 * ra(GN[n]):.1f}')
    for a, b in MESHES:
        d = math.dist(G_C[a], G_C[b])
        lines.append(f'{a} - {b}: centre distance {d:.3f} (pitch {rp(GN[a]) + rp(GN[b]):.3f})')
    names = list(G_C)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if (a, b) in MESHES or (b, a) in MESHES:
                continue
            gap = math.dist(G_C[a], G_C[b]) - ra(GN[a]) - ra(GN[b])
            lines.append(f'{a} / {b}: tip circles {gap:.1f} apart')
    hx = STANDOFF_AF / math.sqrt(3)
    for n in names:
        lines.append(f'standoff / {n}: {math.dist(STANDOFF_C, G_C[n]) - ra(GN[n]) - hx:.1f} clear')
    return '\n'.join(lines)


if __name__ == '__main__':
    print(layout())


# ---------------- Fusion ----------------
def _child(parent_occ, name):
    comp = parent_occ.component
    for o in list(comp.occurrences):
        if o.component.name == name:
            o.deleteMe()
    occ = comp.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    occ.component.name = name
    return occ


def _root_comp(name):
    o = occ_by_name(name)
    if o:
        o.deleteMe()
    occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    occ.component.name = name
    return occ


def _flywheel_eclip():
    for b in occ_by_name('Flywheel').component.bRepBodies:
        if b.name.startswith('E-clip') and abs(span(b)[0][0] - ECLIPS[0][0]) < 0.1:
            return b


def _set_hidden(state):
    for b in occ_by_name('Hood').component.bRepBodies:
        if b.name.startswith(HIDE):
            b.isLightBulbOn = not state
    e = _flywheel_eclip()                        # replaced by the 1.1 spacer; the clip moves to the shaft end
    if e:
        e.isLightBulbOn = not state


def _at_zero(fn):
    """Run fn(hood_occ) with the hood at alpha 0 (model-space sketches and the sweep need it), then put it back."""
    hood_occ = occ_by_name('Hood')
    jm = joint(J_HOOD).jointMotion
    keep = jm.rotationValue
    jm.rotationValue = 0.0
    adsk.doEvents()
    try:
        if not hood_occ.transform2.isEqualTo(adsk.core.Matrix3D.create()):
            raise RuntimeError('hood did not return to alpha 0')
        return fn(hood_occ)
    finally:
        jm.rotationValue = keep
        print(f'hood joint back at {keep / D2R:.1f} deg')


def gear_body(comp, name, n, cy, cz, phase, bore):
    """Spur gear, module GM, GEAR_X wide: straight-flank (20 deg) teeth, close enough to check mesh and clearance."""
    r_p, r_a, r_f = rp(n), ra(n), rf(n)
    t20 = math.tan(20 * D2R)
    pts = []
    for k in range(n):
        c = phase + k * 2 * math.pi / n
        hw_a = (math.pi * GM / 4 - GM * t20 - BACKLASH) / r_a
        hw_f = min((math.pi * GM / 4 + 1.25 * GM * t20 - BACKLASH) / r_f, math.pi / n - 0.01)
        for r, a in ((r_f, c - hw_f), (r_a, c - hw_a), (r_a, c + hw_a), (r_f, c + hw_f)):
            pts.append((cy + r * math.cos(a), cz + r * math.sin(a)))
    s = sketch_at(comp, GEAR_X[0])
    poly(s, pts)
    circle(s, cy, cz, bore)
    return ext_op(comp, s, GEAR_X[1] - GEAR_X[0], NEW, pick=annulus, name=name)


def build_upper_wheel_v4():
    guard()
    old = occ_by_name(OLD_DRIVE)
    if old:
        old.deleteMe()
    _at_zero(_build)
    print(layout())


def _build(hood_occ):
    wy, wz = UW_C
    steel = _appearance('SV4 steel', (190, 190, 196))
    gear_look = _appearance('SV4 Gear (nylon)', (235, 235, 225))

    # --- on the flywheel axis (fixed frame, spins with the flywheel) ---
    gd = _root_comp(GD_COMP).component
    sh = ring_body(gd, *FLY_EXT, 8.0, None, f'Flywheel shaft extension (cut the REX shaft 169: -142..27)')
    rex_flats(gd, sh, *FLY_EXT, 0, 0)
    gear_body(gd, f'Gear {GN["driver"]}T m{GM:g} driver (flywheel shaft)', GN['driver'], 0, 0, G_PH['driver'], 8.0)
    ring_body(gd, *FLY_SP, SPACER_D, 8.2, f'Spacer {FLY_SP[1] - FLY_SP[0]:.1f} mm driver (in place of the e-clip)')
    ring_body(gd, *PLATE_SP, SPACER_D, 8.2, f'Spacer {PLATE_SP[1] - PLATE_SP[0]:g} mm plate bearing to driver')
    ring_body(gd, *SHAFT_ECLIP, 11.8, 8.0, 'E-clip 2106 8mm REX flywheel (moved to the new shaft end)')
    for b in gd.bRepBodies:
        b.appearance = gear_look if b.name.startswith('Gear') else steel

    # --- on the hood ---
    comp = _child(hood_occ, UW_COMP).component
    sh = ring_body(comp, *UW_SHAFT, 8.0, None, f'Shaft 8mm REX upper {UW_SHAFT[1] - UW_SHAFT[0]:g} mm', wy, wz)
    rex_flats(comp, sh, *UW_SHAFT, wy, wz)
    ring_body(comp, *UW_TYRE, UW_D, 8.0, f'Upper wheel tyre Ø{UW_D:g}x20 (printed hub, TPU tread)', wy, wz)
    for i, (x0, x1) in enumerate(UW_DISCS):
        ring_body(comp, x0, x1, UW_DISC_D, 8.0, f'Steel disc Ø{UW_DISC_D:g}x{x1 - x0:g} {"AB"[i]}', wy, wz)
    for spec, n in zip(UW_BRG, ('gear plate', '-x ear', '+x lobe')):
        bearing_at(comp, spec, f'Bearing 1611-0514-4008 upper {n}', wy, wz)
    bearing_at(comp, PLATE_BRG, 'Bearing 1611-0514-4008 gear plate on flywheel shaft', 0, 0)
    for x0, x1 in UW_SPACERS:
        ring_body(comp, x0, x1, SPACER_D, 8.2, f'Spacer {x1 - x0:g} mm upper (printed)', wy, wz)
    for x0, x1 in UW_ECLIPS:
        ring_body(comp, x0, x1, 11.8, 8.0, 'E-clip 2106 8mm REX upper', wy, wz)
    gear_body(comp, f'Gear {GN["wheel"]}T m{GM:g} wheel', GN['wheel'], wy, wz, G_PH['wheel'], 8.0)
    for n in ('idler A', 'idler B'):
        cy, cz = G_C[n]
        gear_body(comp, f'Gear {GN[n]}T m{GM:g} {n} (2x MF148ZZ pressed in)', GN[n], cy, cz, G_PH[n], 14.0)
        ring_body(comp, *GEAR_X, 14.0, 8.0, f'Bearings 2x MF148ZZ 8x14x4 {n}', cy, cz)
        ring_body(comp, *PIN_X, 8.0, None, f'Pin Ø8x{PIN_X[1] - PIN_X[0]:.1f} steel {n} (pressed in the plate)', cy, cz)
        ring_body(comp, *IDLER_WASHER, 11.0, 8.2, f'Washer {IDLER_WASHER[1] - IDLER_WASHER[0]:g} mm {n}', cy, cz)
        ring_body(comp, *PIN_ECLIP, 13.0, 8.0, f'E-clip Ø8 pin {n}', cy, cz)
    sy, sz = STANDOFF_C
    s = sketch_at(comp, STANDOFF_X[0])
    poly(s, hex_pts(sy, sz, STANDOFF_AF))
    circle(s, sy, sz, 4.2)
    ext_op(comp, s, STANDOFF_X[1] - STANDOFF_X[0], NEW, pick=annulus,
           name=f'Standoff M5 hex 12 A/F x {STANDOFF_X[1] - STANDOFF_X[0]:.1f} (plate to ear)')

    # gear plate
    boss = lambda c, r, n=36: arc_pts(c[0], c[1], r, 0, 2 * math.pi, n)[:-1]
    s = sketch_at(comp, PLATE_X[0])
    poly(s, _hull(boss((0, 0), 12.0) + boss(G_C['idler A'], 9.0) + boss(G_C['idler B'], 9.0) +
                  boss(UW_C, 12.0) + boss(STANDOFF_C, 9.0)))
    plate = ext_op(comp, s, PLATE_X[1] - PLATE_X[0], NEW, name='Gear plate (printed, 6 mm)')
    cut(comp, plate, *PLATE_X, lambda s: [circle(s, 0, 0, SEAT_D), circle(s, wy, wz, SEAT_D), circle(s, sy, sz, 5.5)] +
        [circle(s, *G_C[n], 8.0) for n in ('idler A', 'idler B')])

    # -x ear (wheel bearing + standoff) and +x lobe (wheel bearing)
    r0, a0, a1 = ROOT
    rootp = arc_pts(0, 0, r0, a0 * D2R, a1 * D2R, 12)
    s = sketch_at(comp, EAR_X[0])
    poly(s, _hull(rootp + boss(UW_C, 11.0) + boss(STANDOFF_C, 9.0)))
    ear = ext_op(comp, s, EAR_X[1] - EAR_X[0], NEW, name='Upper ear -x (merge into hood): wheel bearing + standoff')
    cut(comp, ear, *EAR_X, lambda s: [circle(s, wy, wz, SEAT_D), circle(s, sy, sz, 5.5)])
    cut(comp, ear, EAR_X[1] - SCREW_CB[1], EAR_X[1], lambda s: circle(s, sy, sz, SCREW_CB[0]))
    s = sketch_at(comp, LOBE_X[0])
    poly(s, _hull(arc_pts(0, 0, r0, a0 * D2R, (UW_TH + 8) * D2R, 8) + boss(UW_C, 11.0)))
    lobe = ext_op(comp, s, LOBE_X[1] - LOBE_X[0], NEW, name='Upper lobe +x (merge into hood): wheel bearing')
    cut(comp, lobe, *LOBE_X, lambda s: circle(s, wy, wz, SEAT_D))

    _set_hidden(True)
    occ = [o for o in hood_occ.childOccurrences if o.component.name == UW_COMP][0]
    occ.appearance = _appearance('SV4 Upper Wheel', (245, 175, 40))
    dark = _appearance('SV4 Chain', (45, 45, 50))
    for b in comp.bRepBodies:
        if b.name.startswith(('Shaft', 'E-clip', 'Bearing', 'Steel', 'Pin', 'Washer', 'Standoff')):
            b.appearance = steel
        elif b.name.startswith('Upper wheel tyre'):
            b.appearance = dark
        elif b.name.startswith('Gear '):
            b.appearance = gear_look


def remove_upper_wheel_v4():
    guard()
    for o in list(occ_by_name('Hood').component.occurrences):
        if o.component.name == UW_COMP:
            o.deleteMe()
    for n in (GD_COMP, OLD_DRIVE):
        o = occ_by_name(n)
        if o:
            o.deleteMe()
    _set_hidden(False)
    print('upper wheel removed')


def _uw_bodies():
    for o in occ_by_name('Hood').childOccurrences:
        if o.component.name == UW_COMP:
            return [b for b in o.bRepBodies if b.isLightBulbOn]
    raise RuntimeError('no Upper Wheel component; build it first')


def _gear(bodies, name):
    return [b for b in bodies if b.name.startswith('Gear ') and name in b.name][0]


def check_upper_wheel_v4(step=5, limit=3.0):
    """1) new parts against the hood (alpha 0), each other and the fixed parts; 2) gear mesh overlap;
    3) hood swept alpha -45..+5 against every fixed part; 4) the ball (Ø71.1) through the pinch and 150 mm past it."""
    guard()
    _at_zero(lambda occ: _check(step, limit))


def _check(step, limit):
    uw = _uw_bodies()
    hood = [b for b in occ_by_name('Hood').bRepBodies if b.isLightBulbOn]
    fixed = [(c, b) for c, b in _bodies() if c != 'Hood' and b.isLightBulbOn]
    gd = [b for c, b in fixed if c == GD_COMP]
    driver = _gear(gd, 'driver')
    idler_a = _gear(uw, 'idler A')
    out = []

    def ov(a, b):
        if not a.boundingBox.intersects(b.boundingBox):
            return 0.0
        return _vol(a, b)

    for a in uw:
        if a.name.startswith(('Upper ear', 'Upper lobe')):
            continue                              # these are meant to merge into the hood
        for b in hood:
            v = ov(a, b)
            if v > 0.01:
                out.append(f'alpha 0: {a.name} x Hood/{b.name}: {v:.2f} mm3')
    for i, a in enumerate(uw):
        for b in uw[i + 1:]:
            if a.name.startswith('Gear ') and b.name.startswith('Gear '):
                continue                          # mesh pairs reported below; non-meshing gears are far apart
            v = ov(a, b)
            if v > 0.01:
                out.append(f'internal: {a.name} x {b.name}: {v:.2f} mm3')
    for a in gd:
        for c, b in fixed:
            if c == GD_COMP:
                continue
            v = ov(a, b)
            if v > 0.01:
                out.append(f'gear drive: {a.name} x {c}/{b.name}: {v:.2f} mm3')
    mesh = [(driver, idler_a), (idler_a, _gear(uw, 'idler B')), (_gear(uw, 'idler B'), _gear(uw, 'wheel'))]
    mesh_v = [round(ov(a, b), 3) for a, b in mesh]

    mm = app.measureManager
    near = {}
    on_axis = ('Bearing 1611-0514-4008 gear plate on flywheel shaft', 'Gear plate')
    for al in range(int(HOOD_LIMITS[0]), int(HOOD_LIMITS[1]) + 1, step):
        for a in uw:
            t = _rot_x(a, al)
            tb = t.boundingBox.copy()
            tb.expand(P3.create(tb.minPoint.x - limit / 10, tb.minPoint.y - limit / 10, tb.minPoint.z - limit / 10))
            tb.expand(P3.create(tb.maxPoint.x + limit / 10, tb.maxPoint.y + limit / 10, tb.maxPoint.z + limit / 10))
            for c, f in fixed:
                if not tb.intersects(f.boundingBox):
                    continue
                if a.name == idler_a.name and f.name == driver.name:
                    continue                      # in mesh at every alpha (idler A rolls round the driver)
                v = _vol(t, f)
                if v > 0.01:
                    out.append(f'alpha {al}: {a.name} x {c}/{f.name}: {v:.2f} mm3')
                if c == GD_COMP and a.name.startswith(on_axis):
                    continue                      # rides on / beside the flywheel shaft by design
                d = mm.measureMinimumDistance(t, f).value * 10
                key = (a.name, c + '/' + f.name)
                if d < limit and d < near.get(key, (1e9, 0))[0]:
                    near[key] = (d, al)
    # ball: centre on r = 48 + 35.55 - 1.5 around the flywheel up to the pinch, then straight along the tangent
    tbm, rb, rc = _tbm(), BALL_D / 2, 48.0 + BALL_D / 2 - 1.5
    exit_t = UW_TH + 4.0
    pts = [polar(rc, t) for t in range(0, int(exit_t) + 1, 4)]
    ex, ez = polar(rc, exit_t)
    d = (-math.sin(exit_t * D2R), math.cos(exit_t * D2R))
    pts += [(ex + d[0] * s, ez + d[1] * s) for s in range(10, 160, 10)]
    lane_c = (LANE[0] + LANE[1]) / 2
    ball_hits = {}
    for i, (y, z) in enumerate(pts):
        ball = tbm.createSphere(P3.create(lane_c * CM, y * CM, z * CM), rb * CM)
        for a in uw:
            if a.name.startswith(('Upper wheel tyre', 'Steel')):
                continue                          # the tyre is meant to touch it
            if ball.boundingBox.intersects(a.boundingBox):
                v = _vol(ball, a)
                if v > 0.01:
                    ball_hits.setdefault(a.name, []).append(i)
    print('overlaps:', '\n'.join(out) if out else 'none')
    print('gear mesh overlap mm3 (driver-A, A-B, B-wheel) at alpha 0:', mesh_v)
    print(f'closest approaches under {limit} mm:')
    for (h, f), (dd, al) in sorted(near.items(), key=lambda kv: kv[1][0]):
        print(f'  {dd:5.2f} at alpha {al:3d}: {h} x {f}')
    tyre = [a for a in uw if a.name.startswith('Upper wheel tyre')][0]
    sq = []
    for t in (UW_TH - 6, UW_TH - 3, UW_TH, UW_TH + 3):
        y, z = polar(rc, t)
        sq.append(round(_vol(tbm.createSphere(P3.create(lane_c * CM, y * CM, z * CM), rb * CM), tyre), 1))
    print('ball path (hood frame, alpha-independent): hits', ball_hits if ball_hits else 'none',
          '| tyre overlap mm3 at t', [UW_TH - 6, UW_TH - 3, UW_TH, UW_TH + 3], sq)
