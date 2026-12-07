# shooter v5 = v4 with a small powered topspin wheel where the rollers were, geared along the hood's -x face.
#   - The -x frame (side plate, channel, flywheel/feed -x bearings, sprockets, chains, motor) moves DELTA outward,
#     which opens a gear plane between the hood's -x face (x -80.3) and the side plate.
#   - Driver gear on the flywheel shaft in that plane; idlers on pins in the hood -x wall; wheel gear on the
#     upper-wheel shaft. Odd mesh count, so the wheel turns opposite the flywheel (topspin).
# Builds into its OWN new Fusion document (attribute sv5). Never touches `shooter v4` or `shooter v2`.
#
# In Fusion:  g = {}; exec(open(r'...\build_v5.py', encoding='utf-8').read(), g)
#             g['new_doc_v5']()                       # once: creates and activates the v5 document
#             g['build_all_v5'](); g['build_motion_v5'](); g['apply_colors_v5']()
# Checks: check_static_v4, sweep_v5, mesh_v4 (ring gear), mesh_v5 (upper train), ball_v5, ball_feed_v4.
# Frame as build_v4.py: x = flywheel shaft, (y, z) from the flywheel axis, +z up, mm.
import math, adsk.core, adsk.fusion

V5_DIR = r'C:\Users\Adamh\OneDrive\Desktop\FTC-Robot\Mechanical\shooter-v2'
exec(open(V5_DIR + r'\build_v4.py').read(), globals())

# ---------------- -x frame moves out by DELTA ----------------
DELTA = globals().get('DELTA_OVERRIDE', 8.0)    # gears 5 wide at x -86..-81, idler pins end -88, plate inner face -89
                                                # (build_v6.py sets DELTA_OVERRIDE before exec to make room for its cover)


def _sx(r):
    return tuple(v - DELTA for v in r)


PLATE_MX, WEB_M, FLG_M = _sx(PLATE_MX), _sx(WEB_M), _sx(FLG_M)
BRG_SIDE_M = (BRG_SIDE_M[0] - DELTA, BRG_SIDE_M[1] - DELTA, True)
SPR_PLATE, SPR_HUB = _sx(SPR_PLATE), _sx(SPR_HUB)
FEED_SPR_PLATE, FEED_SPR_HUB = _sx(FEED_SPR_PLATE), _sx(FEED_SPR_HUB)
CHAIN_ENV, FEED_CHAIN_ENV = _sx(CHAIN_ENV), _sx(FEED_CHAIN_ENV)
_SP_OUT = [_sx(SPACERS[0]), _sx(SPACERS[1])]          # between the sprockets, sprocket to side bearing
_SP_P = [SPACERS[3], SPACERS[4]]                       # +x side, unchanged
ECLIPS = [_sx(ECLIPS[0]), ECLIPS[1]]
SHAFT_X = (SHAFT_X[0] - DELTA, SHAFT_X[1])
MOTOR_X = (PLATE_MX[0], PLATE_MX[0] + MOTOR_LEN)       # face stays on the -x channel web
MOTOR_SPACER = _sx(MOTOR_SPACER)
FEED_BRG_M = (FEED_BRG_M[0] - DELTA, FEED_BRG_M[1] - DELTA, True)
FEED_SPACERS = [_sx(FEED_SPACERS[0]), (FEED_BRG_M[1], FEED_WHEELS[0][0]), FEED_SPACERS[2]]
FEED_ECLIPS = [_sx(FEED_ECLIPS[0]), FEED_ECLIPS[1]]
FEED_SHAFT_X = (FEED_SHAFT_X[0] - DELTA, FEED_SHAFT_X[1])
GUIDE_PIN_X = (GUIDE_PIN_X[0] - DELTA, GUIDE_PIN_X[1])
# SPACERS (the flywheel stack) is completed in the gear-train section: the old 4 mm spacer between the side
# bearing and the hood bearing becomes spacer + driver gear + spacer.


# ---------------- involute spur gears (module m, optional profile shift x) ----------------
ROOT_FILLET = globals().get('ROOT_FILLET_OVERRIDE', 0.0)   # rack tip radius / m for gear_body; 0 = old sharp root
                                                           # (build_v6.py sets 0.38 before exec: the generated fillet)


def trochoid_fillet(m, n, shift, rho_k=0.38, nph=400):
    """Root fillet a standard 20 deg rack cutter (addendum 1.25 m, tip radius rho_k * m) generates: the envelope of
    its tip round, from rf up to the form radius where the involute takes over. Returns sorted (r, half-angle)
    for a tooth centred at angle 0, before any backlash thinning. Checked against a brute-force rack cut to
    0.008 mm (2026-12-07) for n 14-96, shift -0.25..+0.25. Not valid with undercut, hence the assert."""
    assert n >= 17 * (1 - shift), f'{n}T shift {shift:+.2f} is undercut: the fillet model does not apply'
    a0 = 20 * D2R
    R = m * n / 2
    rho = rho_k * m
    dc = 1.25 * m - rho                                     # round centre below the datum line (toward the gear)
    ac = math.pi * m / 4 - dc * math.tan(a0) - rho / math.cos(a0)
    r = R + shift * m - dc
    out = set()
    for i in range(-nph, nph + 1):
        p = 1.2 * i / nph                                   # roll angle
        c, s = math.cos(p), math.sin(p)
        tt = ac - R * p
        C = (r * c - tt * s, r * s + tt * c)                # round centre, gear frame
        dC = (-r * s + R * s - tt * c, r * c - R * c - tt * s)
        L = math.hypot(*dC)
        nv = (dC[1] / L, -dC[0] / L)                        # envelope normal (offset direction)
        na = -nv[0] * s + nv[1] * c                         # same normal in the rack frame (a, d)
        nd = -(nv[0] * c + nv[1] * s)
        if nd < 0:
            nv, na, nd = (-nv[0], -nv[1]), -na, -nd
        if a0 - 1e-9 <= math.atan2(nd, na) <= math.pi / 2 + 1e-9:   # contact on the tip round, not its extension
            Q = (C[0] + rho * nv[0], C[1] + rho * nv[1])
            out.add((round(math.hypot(*Q), 9), round(math.pi / n - math.atan2(Q[1], Q[0]), 12)))
    assert len(out) > 3, f'{n}T shift {shift:+.2f}: too few fillet samples'
    return sorted(out)


def gear_pts_m(cy, cz, m, n, centres, shift=0.0, back=0.15, nfl=8, fillet=0.0, nfil=6):
    """CCW outline for teeth centred at `centres` (rad). shift = profile shift coefficient (+ for small pinions).
    fillet = rack tip radius / m (0.38 standard): draws the generated trochoid root fillet. 0 keeps the old outline
    (radial flank below the base circle, sharp root corner), which costs 2-33 % of the Lewis Y.
    With the fillet the mating tip passes the fillet top by only 0.007-0.04 mm when one flank drives (v6 train,
    CD_PLAY 0.1), so keep CD_PLAY >= 0.1: never run these gears below the standard centre distance."""
    a0 = 20 * D2R
    R = m * n / 2
    rb = R * math.cos(a0)
    ra, rf = R + m * (1 + shift), R - m * (1.25 - shift)

    def psi(r):
        ar = math.acos(rb / max(r, rb))
        return math.pi / (2 * n) + 2 * shift * math.tan(a0) / n + inv(a0) - inv(ar) - back / (2 * r)

    if fillet > 0:
        fl = trochoid_fillet(m, n, shift, fillet)
        r_form = fl[-1][0]

        def h_fil(rr):
            for (r0, h0), (r1, h1) in zip(fl, fl[1:]):
                if r0 <= rr <= r1:
                    return h0 + (h1 - h0) * (rr - r0) / (r1 - r0) if r1 > r0 else h0
            return fl[0][1] if rr < fl[0][0] else fl[-1][1]
        fr = [rf + (r_form - rf) * (1 - math.cos(math.pi / 2 * i / nfil)) for i in range(nfil + 1)]   # dense near rf
        prof = [(rr, h_fil(rr) - back / (2 * rr)) for rr in fr]
        prof += [(rr, psi(rr)) for rr in (r_form + (ra - r_form) * i / nfl for i in range(1, nfl + 1))]
    else:
        r0 = max(rf, rb)
        prof = [(rf, min(psi(rf), math.pi / n - 0.004))]
        prof += [(r, psi(r)) for r in ([rf] if rf < rb else []) + [r0 + (ra - r0) * i / nfl for i in range(nfl + 1)]
                 if r > rf]
    P = lambda r, t: (cy + r * math.cos(t), cz + r * math.sin(t))
    pts = []
    hw = prof[0][1]
    for k, tc in enumerate(centres):
        pts += [P(r, tc - h) for r, h in prof]
        pts += [P(ra, tc - psi(ra) + 2 * psi(ra) * i / 3) for i in range(1, 3)]
        pts += [P(r, tc + h) for r, h in reversed(prof)]
        if k + 1 < len(centres) or len(centres) == n:
            nxt = centres[(k + 1) % len(centres)] + (2 * math.pi if k + 1 == len(centres) else 0)
            a, b = tc + hw, nxt - hw
            pts += [P(rf, a + (b - a) * i / 3) for i in range(1, 3)]
    return pts, ra, rf


# ---------------- upper wheel and gear train (layout from the v5 layout study, 2026-12-06) ----------------
GM, GEAR_X = 1.0, (-86.0, -81.0)                # module 1, 5 wide; 0.7 off the hood face, 3.0 off the plate
GN = {'driver': 96, 'idler 1': 44, 'idler 2': 40, 'wheel': 16}
GSHIFT = {'driver': 0.0, 'idler 1': 0.0, 'idler 2': -0.1, 'wheel': 0.1}   # 16T is just under the 17T undercut limit
CD_PLAY = 0.10                                  # added to every centre distance (backlash)
TOOTH_BACK = 0.05
UW_D, UW_TH = 24.0, 69.5                        # Ø24 wheel where the rollers were
UW_R = LINER_R_IN + UW_D / 2                    # 128.1: keeps the 3 mm squeeze
IDLER1_TH = 71.874                              # puts idler 2 at hood 80 deg, r 110.3 (14.9 deg past the groove end)
MESHES = [('driver', 'idler 1'), ('idler 1', 'idler 2'), ('idler 2', 'wheel')]
RATIO = GN['driver'] / GN['wheel']
K = RATIO * (UW_D / 2) / WHEEL_R                # 1.5


def polar(r, t):
    return (r * math.cos(t * D2R), r * math.sin(t * D2R))


def _rp(n):
    return GM * n / 2


def _cd(a, b):
    return _rp(GN[a]) + _rp(GN[b]) + CD_PLAY


def _inter(c0, r0, c1, r1):
    """The two intersections of two circles, (y, z)."""
    dy, dz = c1[0] - c0[0], c1[1] - c0[1]
    d = math.hypot(dy, dz)
    a = (r0 * r0 - r1 * r1 + d * d) / (2 * d)
    h = math.sqrt(r0 * r0 - a * a)
    py, pz = c0[0] + a * dy / d, c0[1] + a * dz / d
    return [(py - h * dz / d, pz + h * dy / d), (py + h * dz / d, pz - h * dy / d)]


G_C = {'driver': (0.0, 0.0), 'wheel': polar(UW_R, UW_TH)}
G_C['idler 1'] = polar(_cd('driver', 'idler 1'), IDLER1_TH)
G_C['idler 2'] = max(_inter(G_C['idler 1'], _cd('idler 1', 'idler 2'), G_C['wheel'], _cd('idler 2', 'wheel')),
                     key=lambda p: math.atan2(p[1], p[0]))       # the one further round (hood ~80 deg)


def _phases():
    """Tooth-centre angle of tooth 0 on each gear so every pair meshes tooth-into-gap on the line of centres."""
    ph = {'driver': 0.0}
    for a, b in MESHES:
        (ay, az), (by, bz) = G_C[a], G_C[b]
        th = math.atan2(bz - az, by - ay)
        pa = 2 * math.pi / GN[a]
        da = ((th - ph[a] + pa / 2) % pa) - pa / 2               # line angle minus a's nearest tooth centre
        ph[b] = th + math.pi + (_rp(GN[a]) / _rp(GN[b])) * da + math.pi / GN[b]
    return ph


G_PH = _phases()

# x stacks
DRIVER_BOSS = (GEAR_X[1], -79.5)                # Ø9.6 boss into the hood bearing counterbore, on the inner race only
BOSS_D = 9.6
SPACERS = _SP_OUT + [(BRG_SIDE_M[1], GEAR_X[0])] + _SP_P   # (-91.5, -86): side bearing to driver
IDLER_PIN_X = (-88.0, -72.5)                    # Ø8 silver-steel pin (unhardened, groove turned), pressed 7.8 in the wall
IDLER_BRG_X = (-85.0, -81.0)                    # MR148ZZ 8x14x4 in a pocket from the inboard face, 1.0 lip outboard
IDLER_SHIM_IN, IDLER_SHIM_OUT = (-81.0, SIDE_M[0]), (-86.1, -85.0)   # outer shim passes the Ø12 lip
IDLER_CLIP = (-86.8, -86.1)                     # clip just outside the lip; 1.2 of pin past the groove
UW_SHAFT = (-87.6, 17.4)                        # 8 mm REX, 105 long
UW_BRG = [(-79.5, -74.5, True), (-74.5, -69.5, False), (5.5, 10.5, True), (10.5, 15.5, False)]  # snap seats as the flywheel
UW_CLIPS = [(-86.8, -86.0), (15.8, 16.6)]
UW_TREAD, UW_NOSES = (-68.2, 4.1), [(-69.2, -68.2), (4.1, 5.2)]   # Ø10 noses step over the seat hooks
UW_LOBE_D = 24.0
SIDE_TH_M = (-2.0, 86.0)                        # -x wall sector now reaches idler 2 (was 76)
# motor rear sleeve: collar on the motor body, end ring, spigot into the +x plate Ø39 hole, slot for the leads
SLEEVE_COLLAR = (4.0, 14.5, 41.0, 37.95)        # 10.5 on the motor, 1.5 wall, 0.25 diametral clearance
SLEEVE_END = (14.5, PLATE_PX[0], 41.0, 30.0)
SLEEVE_SPIGOT = (PLATE_PX[0], PLATE_PX[1], 38.8, 30.0)
SLEEVE_SLOT = (MOTOR_A + 12.0, MOTOR_A + 30.0, -6.0, 6.0)   # along, offset: lead exit, lines up with the plate notch

# guide stop: same place, Ø4 x 14 hardened dowel across the wider gap
PIN_D = 4.0
GROOVE_W = 4.9
GROOVE_END = (GROOVE_W - (PIN_D + 0.2)) / 2 / PIN_R


def layout_v5():
    out = [f'delta {DELTA}, ratio {RATIO:.2f}, k {K:.2f}']
    for n, (y, z) in G_C.items():
        out.append(f'{n:8s} {GN[n]:2d}T shift {GSHIFT[n]:+.1f} ({y:8.3f}, {z:8.3f}) r {math.hypot(y, z):7.3f} '
                   f'at {math.degrees(math.atan2(z, y)):6.2f} deg  tip r {GM * (GN[n] / 2 + 1 + GSHIFT[n]):.2f}')
    for a, b in MESHES:
        out.append(f'{a} - {b}: {math.dist(G_C[a], G_C[b]):.3f} (pitch sum {_rp(GN[a]) + _rp(GN[b]):.1f})')
    return '\n'.join(out)



# ---------------- document guard ----------------
def guard():
    if not design.attributes.itemByName('sv5', 'doc'):
        raise RuntimeError(f'active document "{app.activeDocument.name}" is not the v5 build; activate it first')


def new_doc_v5():
    global design, root
    app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    des = adsk.fusion.Design.cast(app.activeProduct)
    des.designType = adsk.fusion.DesignTypes.ParametricDesignType
    des.designIntent = adsk.fusion.DesignIntentTypes.HybridDesignIntentType
    des.attributes.add('sv5', 'doc', '1')
    design, root = des, des.rootComponent
    print('new v5 document', app.activeDocument.name)


# ---------------- builders that change ----------------
def gear_body(comp, role, bore_d, name):
    cy, cz = G_C[role]
    n = GN[role]
    centres = [G_PH[role] + k * 2 * math.pi / n for k in range(n)]
    pts, ra, rf = gear_pts_m(cy, cz, GM, n, centres, shift=GSHIFT[role], back=TOOTH_BACK, fillet=ROOT_FILLET)
    s = sketch_at(comp, GEAR_X[0])
    poly(s, pts)
    circle(s, cy, cz, bore_d)
    b = ext_op(comp, s, GEAR_X[1] - GEAR_X[0], NEW, pick=annulus, name=name)
    expect_x(b, *GEAR_X)
    return b


def build_flywheel_v5():
    build_flywheel_v4()
    comp = occ_by_name('Flywheel').component          # get_comp() would delete and recreate it
    shaft = [b for b in comp.bRepBodies if b.name.startswith('Shaft')][0]
    rex_flats(comp, shaft, *SHAFT_X, 0, 0)            # the driver keys on the hex
    d = gear_body(comp, 'driver', REX_BORE_D, f'Gear {GN["driver"]}T m1 driver (PA12-CF/POM, REX bore)')
    add_ring(comp, d, *DRIVER_BOSS, BOSS_D, REX_BORE_D)
    rex_bore(comp, d, GEAR_X[0], DRIVER_BOSS[1], 0, 0)


def build_hood_v5():
    """build_hood_v4 without the rollers: -x sector to 86 deg, Ø24 lobes and snap seats for the upper wheel,
    idler pin holes, wider groove for the Ø4 dowel."""
    guard()
    comp = get_comp('Hood')
    wy, wz = G_C['wheel']
    a0m, a1m = SIDE_TH_M[0] * D2R, SIDE_TH_M[1] * D2R
    s = sketch_at(comp, SIDE_M[0])
    poly(s, arc_pts(0, 0, HUB_R, a1m, a0m + 2 * math.pi, 48) + arc_pts(0, 0, SIDE_R_M, a0m, a1m, 60))
    hood = ext_op(comp, s, SIDE_M[1] - SIDE_M[0], NEW, name='Hood (printed)')
    join(comp, hood, *SIDE_M, lambda s: circle(s, wy, wz, UW_LOBE_D))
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
    join(comp, hood, *SIDE_P, lambda s: circle(s, wy, wz, UW_LOBE_D))
    for x0, x1 in RIB_X:
        join(comp, hood, x0, x1, lambda s: poly(s, arc_pts(0, 0, LINER_R_OUT - 0.5, a0, a1, 48) +
                                                arc_pts(0, 0, RIB_R, a1, a0, 48)))
    centres = [(PINION_TH + 360.0 / SECTOR_N * k) * D2R for k in SECTOR_K]
    pts, rf, _ = gear_pts(0, 0, SECTOR_R, SECTOR_N, centres)
    half = math.pi / SECTOR_N
    t0, t1 = centres[0] - half, centres[-1] + half
    outline = [(SECTOR_R_IN * math.cos(t0), SECTOR_R_IN * math.sin(t0)), (rf * math.cos(t0), rf * math.sin(t0))]
    outline += pts + [(rf * math.cos(t1), rf * math.sin(t1))]
    outline += arc_pts(0, 0, SECTOR_R_IN, t1, t0, 24)[:-1]
    join(comp, hood, *RING_X, lambda s: poly(s, outline))
    one_body(comp)
    g0 = (PIN_TH - HOOD_LIMITS[1]) * D2R + GROOVE_END
    g1 = (PIN_TH - HOOD_LIMITS[0]) * D2R - GROOVE_END
    gpts = arc_pts(0, 0, PIN_R - GROOVE_W / 2, g0, g1, 40)
    gpts += arc_pts(PIN_R * math.cos(g1), PIN_R * math.sin(g1), GROOVE_W / 2, g1 + math.pi, g1, 8)[1:]
    gpts += arc_pts(0, 0, PIN_R + GROOVE_W / 2, g1, g0, 40)[1:]
    gpts += arc_pts(PIN_R * math.cos(g0), PIN_R * math.sin(g0), GROOVE_W / 2, g0, g0 - math.pi, 8)[1:-1]
    cut(comp, hood, SIDE_M[0], SIDE_M[0] + GROOVE_D, lambda s: poly(s, gpts),
        pick=lambda p: p.areaProperties().area * 100 < 1000)
    for n in ('idler 1', 'idler 2'):                         # blind press holes from the -x face
        cut(comp, hood, SIDE_M[0], IDLER_PIN_X[1], lambda s: circle(s, *G_C[n], 8.0))
    snap_seat(comp, hood, SIDE_M[0], SIDE_M[1], SEAT_D, FACE_M_BED, FACE_M_LANE)
    snap_seat(comp, hood, SIDE_P[0], SIDE_P[1], SEAT_D, FACE_P_LANE, FACE_P_OUT)
    snap_seat(comp, hood, SIDE_M[0], SIDE_M[1], SEAT_D, FACE_M_BED, FACE_M_LANE, wy, wz)
    snap_seat(comp, hood, SIDE_P[0], SIDE_P[1], SEAT_D, FACE_P_LANE, FACE_P_OUT, wy, wz)
    one_body(comp)
    expect_x(hood, SIDE_M[0], RING_X[1])
    for spec, n in zip(BRG_HOOD, 'ABCD'):
        bearing(comp, spec, f'Bearing 1611-0514-4008 hood {n}')
    one_body(comp, 5)
    build_upper_v5(comp)


def build_upper_v5(comp):
    """Hood-mounted: upper wheel, its shaft, bearings, clips, wheel gear, both idlers with pins, bearings, shims, clips."""
    wy, wz = G_C['wheel']
    sh = ring_body(comp, *UW_SHAFT, 8.0, None, f'Shaft 8mm REX upper {UW_SHAFT[1] - UW_SHAFT[0]:g} mm', wy, wz)
    rex_flats(comp, sh, *UW_SHAFT, wy, wz)
    w = ring_body(comp, *UW_TREAD, UW_D, REX_BORE_D, f'Upper wheel Ø{UW_D:g} (printed hub, TPU tread)', wy, wz)
    for x0, x1 in UW_NOSES:
        add_ring(comp, w, x0, x1, 10.0, REX_BORE_D, wy, wz)
    rex_bore(comp, w, UW_NOSES[0][0], UW_NOSES[1][1], wy, wz)
    for spec, n in zip(UW_BRG, ('-x A', '-x B', '+x A', '+x B')):
        bearing_at(comp, spec, f'Bearing 1611-0514-4008 upper {n}', wy, wz)
    for x0, x1 in UW_CLIPS:
        ring_body(comp, x0, x1, 11.8, 8.0, 'E-clip 2106 8mm REX upper', wy, wz)
    g = gear_body(comp, 'wheel', REX_BORE_D, f'Gear {GN["wheel"]}T m1 wheel (+0.1 shift, machined or PA12-CF 100%)')
    add_ring(comp, g, *DRIVER_BOSS, BOSS_D, REX_BORE_D, wy, wz)
    rex_bore(comp, g, GEAR_X[0], DRIVER_BOSS[1], wy, wz)
    for n in ('idler 1', 'idler 2'):
        cy, cz = G_C[n]
        ig = gear_body(comp, n, 12.0, f'Gear {GN[n]}T m1 {n} (PA12-CF/POM)')
        cut(comp, ig, *IDLER_BRG_X, lambda s: circle(s, cy, cz, 14.0))
        ring_body(comp, *IDLER_BRG_X, 14.0, 8.0, f'Bearing MR148ZZ 8x14x4 {n}', cy, cz)
        ring_body(comp, *IDLER_PIN_X, 8.0, None, f'Pin Ø8x{IDLER_PIN_X[1] - IDLER_PIN_X[0]:g} silver steel, grooved {n}',
                  cy, cz)
        ring_body(comp, *IDLER_SHIM_IN, 10.0, 8.0, f'Shim Ø10x0.7 {n} (steel)', cy, cz)
        ring_body(comp, *IDLER_SHIM_OUT, 10.0, 8.0,
                  f'Shim Ø10x{IDLER_SHIM_OUT[1] - IDLER_SHIM_OUT[0]:.1f} {n} (steel)', cy, cz)
        ring_body(comp, *IDLER_CLIP, 13.0, 8.0, f'E-clip Ø8 pin {n}', cy, cz)


def build_drive_v5():
    build_drive_v4()
    comp = occ_by_name('Motor 5203-2402-0001').component
    my, mz = MOTOR_C
    b = ring_body(comp, *SLEEVE_COLLAR, 'Motor rear sleeve (printed), spigot in the +x plate', my, mz)
    for x0, x1, od, idd in (SLEEVE_END, SLEEVE_SPIGOT):
        add_ring(comp, b, x0, x1, od, idd, my, mz)
    a0, a1, o0, o1 = SLEEVE_SLOT
    cut(comp, b, SLEEVE_COLLAR[0], SLEEVE_SPIGOT[1], lambda s: poly(s, [at(a0, o0), at(a1, o0), at(a1, o1), at(a0, o1)]))
    expect_x(b, SLEEVE_COLLAR[0], SLEEVE_SPIGOT[1])


def build_coupons_v5():
    build_coupons_v4()
    occ_by_name('Test Coupons').component.bRepBodies.itemByName('Coupon roller bores (printed)').deleteMe()


def build_tie_v5():
    build_tie_v4()
    pin = occ_by_name('Tie Rod + Guide Pin').component.bRepBodies.itemByName('Guide pin (dowel 3x6)')
    pin.name = f'Guide pin (hardened dowel Ø{PIN_D:g}x{GUIDE_PIN_X[1] - GUIDE_PIN_X[0]:g})'


BUILD_ORDER_V5 = ['build_frame_v4', 'build_plates_v4', 'build_flywheel_v5', 'build_feed_wheel_v4', 'build_drive_v5',
                  'build_hood_v5', 'build_pinion_v4', 'build_servo_v4', 'build_block_v4', 'build_backstop_v4',
                  'build_tie_v5', 'build_screws_v4', 'build_coupons_v5']


def build_all_v5():
    guard()
    _cleanup_motion()
    for n in BUILD_ORDER_V5:
        print('--', n)
        globals()[n]()
    print(layout_v5())


# ---------------- motion and colours ----------------
def _circ_edge_c(occ, r, x, cy, cz):
    for b in occ.bRepBodies:
        for e in b.edges:
            g = e.geometry
            if isinstance(g, adsk.core.Circle3D) and abs(g.radius * 10 - r) < 0.05 and abs(g.normal.x) > 0.99 \
                    and abs(g.center.x * 10 - x) < 0.05 and abs(g.center.y * 10 - cy) < 0.05 \
                    and abs(g.center.z * 10 - cz) < 0.05:
                return e
    raise RuntimeError(f'no circular edge r{r} at x{x} ({cy}, {cz}) in {occ.component.name}')


def build_motion_v5():
    guard()
    _cleanup_motion()
    plates = occ_by_name('Side Plates')
    for n in GROUNDED_V4:
        occ_by_name(n).isGrounded = True
    fly, hood = occ_by_name('Flywheel'), occ_by_name('Hood')
    _revolute(J_FLY, fly, plates, _circ_edge_c(fly, 4.0, HUB_X[1], 0, 0))
    _revolute(J_HOOD, hood, plates, _circ_edge_c(hood, 4.0, BRG_HOOD[3][1], 0, 0))
    pin = occ_by_name('Servo Pinion')
    _revolute(J_PIN, pin, plates, _circ_edge_c(pin, 3.5, PINION_X[0], *PIN_C))
    mot = occ_by_name('Motor Rotor')
    _revolute(J_MOT, mot, plates, _circ_edge_c(mot, 4.0, MOTOR_X[0] - MOTOR_SHAFT, *MOTOR_C))
    feed = occ_by_name('Feed Wheel')
    _revolute(J_FEED, feed, plates, _circ_edge_c(feed, SPACER_D / 2, FEED_SPACERS[-1][1], FEED_Y, FEED_Z))
    build_links()
    link('SV2 feed chain 1:1', J_FLY, '360 deg', J_FEED, '360 deg', False)
    print('motion ok')


def apply_colors_v5():
    apply_colors_v4()
    steel, nylon = _appearance('SV4 steel', (190, 190, 196)), _appearance('SV5 gear nylon', (235, 235, 225))
    tread = _appearance('SV4 Chain', (45, 45, 50))
    for name in ('Hood', 'Flywheel'):
        for b in occ_by_name(name).component.bRepBodies:
            if b.name.startswith('Gear '):
                b.appearance = nylon
            elif b.name.startswith(('Pin ', 'Shim', 'Bearing MR')):
                b.appearance = steel
            elif b.name.startswith('Upper wheel'):
                b.appearance = tread


# ---------------- checks ----------------
def _hb(name):
    return [b for b in occ_by_name('Hood').bRepBodies if b.name.startswith(name)][0]


def mesh_v5():
    """Upper train at alpha 0: overlap per mesh (should be ~0), and the first mesh half a tooth off (must be > 0)."""
    driver = [b for b in occ_by_name('Flywheel').bRepBodies if b.name.startswith('Gear ')][0]
    g = {n: _hb(f'Gear {GN[n]}T m1 {n}') for n in ('idler 1', 'idler 2', 'wheel')}
    g['driver'] = driver
    vs = [round(_vol(g[a], g[b]), 3) for a, b in MESHES]
    probe = _vol(_rot_x(g['idler 1'], 180.0 / GN['idler 1'], *G_C['idler 1']), driver)
    print('upper train mesh overlap mm3 (driver-1, 1-2, 2-wheel):', vs, f'| idler 1 half a tooth off: {probe:.2f} mm3')


def sweep_v5(step=5, limit=3.0, alphas=None):
    """sweep_v4, but idler 1 rolls round the driver (in mesh at every alpha), so that pair is left to mesh_v5."""
    mm = app.measureManager
    allb = _bodies()
    hood = [b for c, b in allb if c == 'Hood']
    other = [(c, b) for c, b in allb if c != 'Hood']
    hits, near = [], {}
    for al in alphas or range(int(HOOD_LIMITS[0]), int(HOOD_LIMITS[1]) + 1, step):
        for hb in hood:
            t = _rot_x(hb, al)
            tb = t.boundingBox.copy()
            tb.expand(P3.create(tb.minPoint.x - limit / 10, tb.minPoint.y - limit / 10, tb.minPoint.z - limit / 10))
            tb.expand(P3.create(tb.maxPoint.x + limit / 10, tb.maxPoint.y + limit / 10, tb.maxPoint.z + limit / 10))
            for c, f in other:
                if not tb.intersects(f.boundingBox):
                    continue
                if f.name == PINION_NAME or (hb.name.startswith('Gear 44T') and f.name.startswith('Gear 96T')):
                    continue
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


def ball_v5():
    """Ball (hood frame, alpha 0) round the liner, through the pinch and 150 mm of straight flight. Hood parts may
    touch it only outside r 115.9 (liner) and at the upper wheel; reports the wheel squeeze overlap."""
    tbm = _tbm()
    hood = [b for b in occ_by_name('Hood').bRepBodies]
    fixed = [(c, b) for c, b in _bodies() if c not in ('Hood', 'Flywheel')]
    R, rc = BALL_D / 2, (WHEEL_R + LINER_R_IN) / 2
    core = tbm.createCylinderOrCone(P3.create(-20, 0, 0), 11.59, P3.create(20, 0, 0), 11.59)
    exit_t = UW_TH + 4.0
    pts = [polar(rc, t) for t in range(int(LINER_TH[0]), int(exit_t) + 1, 3)]
    ey, ez = polar(rc, exit_t)
    d = (-math.sin(exit_t * D2R), math.cos(exit_t * D2R))
    pts += [(ey + d[0] * s, ez + d[1] * s) for s in range(10, 160, 10)]
    hits = {}
    for i, (y, z) in enumerate(pts):
        sph = tbm.createSphere(P3.create(LANE_C * CM, y * CM, z * CM), R * CM)
        inner = tbm.copy(sph)
        tbm.booleanOperation(inner, tbm.copy(core), adsk.fusion.BooleanTypes.IntersectionBooleanType)
        for b in hood:
            if b.name.startswith('Upper wheel'):
                continue
            if b.boundingBox.intersects(sph.boundingBox) and _vol(inner, b) > 0.01:
                hits.setdefault('HOOD ' + b.name, []).append(i)
        for c, b in fixed:
            if b.boundingBox.intersects(sph.boundingBox) and _vol(sph, b) > 0.01:
                hits.setdefault(b.name, []).append(i)
    wheel = _hb('Upper wheel')
    sq = [round(_vol(tbm.createSphere(P3.create(LANE_C * CM, polar(rc, t)[0] * CM, polar(rc, t)[1] * CM), R * CM),
                     wheel), 1) for t in (UW_TH - 6, UW_TH - 3, UW_TH, UW_TH + 3)]
    print('ball path (hood frame):', hits if hits else 'clear', '| wheel squeeze overlap mm3 at t',
          [UW_TH - 6, UW_TH - 3, UW_TH, UW_TH + 3], sq)


def check_all_v5():
    guard()
    print(layout_v5())
    check_static_v4()
    mesh_v5()
    mesh_v4()
    ball_v5()


# ---------------- export (print-v5; never writes into print-v4) ----------------
PRINTS_V5 = [('Hood', 'Hood (printed)', 'hood.stl'),
             ('Hood', 'Upper wheel', 'upper-wheel-hub.stl'),
             ('Hood', 'Gear 44T', 'gear-44T-m1-idler-1.stl'), ('Hood', 'Gear 40T', 'gear-40T-m1-idler-2.stl'),
             ('Hood', 'Gear 16T', 'gear-16T-m1-wheel.stl'), ('Flywheel', 'Gear 96T', 'gear-96T-m1-driver.stl'),
             ('Motor 5203-2402-0001', 'Motor rear sleeve', 'motor-rear-sleeve.stl'),
             ('Side Plates', 'Side plate -x', 'side-plate-minus-x.stl'), ('Side Plates', 'Side plate +x', 'side-plate-plus-x.stl'),
             ('Feed Backstop', 'Feed backstop (printed)', 'feed-backstop.stl'),
             ('Servo Pinion', PINION_NAME, 'servo-pinion-27T-m2.stl'), ('Flywheel', 'Wheel sleeve (printed)', 'wheel-sleeve.stl'),
             ('Test Coupons', 'Coupon bearing seats (printed)', 'coupon-bearing-seats.stl'),
             ('Test Coupons', 'Coupon hook gaps (printed)', 'coupon-hook-gaps.stl'),
             ('Test Coupons', 'Spacer 1.3 mm spare (printed)', 'spacer-1p3mm-spare.stl'),
             ('Test Coupons', 'Spacer 4.2 mm spare (printed)', 'spacer-4p2mm-spare.stl')]


def export_v5(folder=V5_DIR + r'\print-v5'):
    """STLs (not yet laid flat). Every body is looked up first, so a missing one stops before any file is written."""
    guard()
    import os
    jobs = []
    for comp_name, prefix, fn in PRINTS_V5:
        hits = [b for b in occ_by_name(comp_name).component.bRepBodies if b.name.startswith(prefix)]
        if len(hits) != 1:
            raise RuntimeError(f'{comp_name}/{prefix}: {len(hits)} bodies')
        jobs.append((hits[0], fn))
    for comp_name in ('Flywheel', 'Motor Rotor', 'Feed Wheel'):
        for b in occ_by_name(comp_name).component.bRepBodies:
            if b.name.startswith('Spacer'):
                jobs.append((b, f'spacer-{b.name.split()[1].replace(".", "p")}mm.stl'))
    os.makedirs(folder, exist_ok=True)
    em = design.exportManager
    for b, fn in jobs:
        o = em.createSTLExportOptions(b, os.path.join(folder, fn))
        o.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementHigh
        o.isBinaryFormat = True
        em.execute(o)
        print(fn)
