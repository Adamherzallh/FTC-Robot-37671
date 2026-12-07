# shooter v6 = v5 with a Ø48 upper wheel and a 3:1 m1.5 train (42-33-33-14) in the same -x gear plane.
#   Why: the v5 Ø24 wheel needs 6:1 (96T m1 driver), so every mesh runs at 16.6 m/s pitch-line speed at 3300 rpm.
#   A Ø48 wheel at K 1.5 only needs 3:1, so the driver shrinks to rp 31.5 and the pitch-line speed drops to 10.9 m/s.
#   The wheel spins at half the speed (9.9k vs 19.8k rpm at 3300). This is the v4 outboard train (commit df8288a),
#   moved into the v5 gear plane.
#   - Gear plane x -96..-81 (FACE_W 15; v5 5 wide). The gears grow -x from the hood face, so the idler pins, clips,
#     wheel shaft end, case face and the whole -x frame move FACE_E 10 further out than in v5 (plus COVER_E 2.9):
#     DELTA 20.9 (v5: 8). Idlers run on two MR148ZZ each (inboard as v5, outboard in a pocket open to the face).
#   - Wheel centre r 140.1 (liner 116.1 + 24, 3 mm squeeze kept), hood 69.5 deg.
#     Tyre x -42..-22, between the hood ribs; Ø14 stems carry it to the v5 noses and seats.
#   - Profile shifts alternate +-0.25 down the chain, so every mesh sums to zero and sits at the standard centre.
#     The 14T needs about +0.18 to avoid undercut.
#   - Train reach 141.3 vs span 140.1, so the chain is nearly straight. The wheel cannot move out more than about
#     1.2 mm (to add squeeze) without re-solving the idlers.
#   - Gear strength: calc_v6.py (Lewis x Barth). 15 mm face with the generated root fillet: weakest margin 1.5 at
#     1326 rpm on the torque basis, below 1 above about 2450 rpm. See V6.md.
#   - Guide pin moves from hood 20 to 10 deg (r 110) so idler 2 clears the groove end; see PIN_TH below.
#   - Gear cover: a printed case screwed to the hood -x face (rides with the hood), face x -100.5..-98.9, wall to
#     -80.3. To fit it the -x frame moves out COVER_E 2.9 more: plate inner face -101.9 (with FACE_E), longer shafts,
#     standoffs and dowel, motor sleeve collar moves. The case also carries the idler pin ends (PIN_SEAT), so the two
#     pins locate it and 6 x M3x25 button heads only clamp it. The hood -x wall grows in-plane to back the case from +x.
#     Concept study: three concepts, adversarially checked; this one is the only one that closes every alpha.
# Builds into its OWN new Fusion document (attribute sv6). Never touches `shooter v5`, `shooter v4` or `shooter v2`.
#
# In Fusion:  g = {}; exec(open(r'...\build_v6.py', encoding='utf-8').read(), g)
#             g['new_doc_v6']()                       # once: creates and activates the v6 document
#             g['build_all_v6'](); g['build_motion_v6'](); g['apply_colors_v6']()
#             (build_all_v6 ends with split_v6: case and gears become sub-components of Hood / Flywheel)
# Checks: check_static_v4, mesh_v6, sweep_v6, ball_v5.
# Plain Python (no Fusion): py build_v6.py prints the 2-D layout and offline clearance checks.
# Frame as build_v4.py: x = flywheel shaft, (y, z) from the flywheel axis, +z up, mm.
import math

V6_DIR = r'C:\Users\Adamh\OneDrive\Desktop\FTC-Robot\Mechanical\shooter-v2'
COVER_E = 2.9                                   # extra -x frame shift for the gear case, user's pick
FACE_W = 15.0                                   # gear face width (v5 5) = 10 x module; margin 1.5 at 1326 rpm in calc_v6
                                                # with no load-distribution factor; user's pick
FACE_E = FACE_W - 5.0                           # the gears grow -x only (hood face at +x), so everything outboard moves
FRAME_E = COVER_E + FACE_E                      # -x frame shift on top of v5's DELTA 8
DELTA_OVERRIDE = 8.0 + FRAME_E                  # read by build_v5.py at exec time (20.9)
ROOT_FILLET_OVERRIDE = 0.38                     # generated trochoid root fillet on every gear (v5 keeps the sharp root)
try:
    import adsk.core, adsk.fusion
    FUSION = True
except ImportError:                             # plain Python: the constants the layout needs, as in build_v4/addons
    FUSION = False
if FUSION:
    exec(open(V6_DIR + r'\build_v5.py', encoding='utf-8').read(), globals())
else:
    D2R = math.pi / 180
    LINER_R_IN, LINER_R_OUT, LINER_TH, WHEEL_R = 116.1, 120.0, (-2.0, 62.0), 48.0
    RIB_X, RIB_R = [(-53.0, -49.0), (-15.0, -11.0)], 124.0
    SIDE_R_M, SIDE_R_P, SIDE_TH = 120.0, 121.5, (-2.0, 76.0)
    HUB_R, SIDE_M = 20.0, (-80.3, -69.5)
    PIN_R, PIN_TH, HOOD_LIMITS, PIN_D = 110.0, 20.0, (-45.0, 5.0), 4.0     # v4/v5 values (build_v4 overrides addons)
    PIN_C, PINION_R, MOD = (150.88, -6.49), 27.0, 2.0
    BALL_D, LANE_C = 71.1, -32.0
    CD_PLAY, TOOTH_BACK = 0.10, 0.05

    def polar(r, t):
        return (r * math.cos(t * D2R), r * math.sin(t * D2R))

    def inv(a):
        return math.tan(a) - a

    def _inter(c0, r0, c1, r1):
        dy, dz = c1[0] - c0[0], c1[1] - c0[1]
        d = math.hypot(dy, dz)
        a = (r0 * r0 - r1 * r1 + d * d) / (2 * d)
        h = math.sqrt(r0 * r0 - a * a)
        py, pz = c0[0] + a * dy / d, c0[1] + a * dz / d
        return [(py - h * dz / d, pz + h * dy / d), (py + h * dz / d, pz - h * dy / d)]

# ---------------- upper wheel and gear train (v6) ----------------
GM = 1.5                                        # GEAR_X (-81 - FACE_W, -81): set in the Fusion block
GN = {'driver': 42, 'idler 1': 33, 'idler 2': 33, 'wheel': 14}
GSHIFT = {'driver': -0.25, 'idler 1': 0.25, 'idler 2': -0.25, 'wheel': 0.25}   # every mesh sums to 0
UW_D, UW_TH = 48.0, 69.5
UW_R = LINER_R_IN + UW_D / 2                    # 140.1: keeps the 3 mm squeeze
IDLER1_TH = UW_TH                               # idler 1 on the wheel line; window is about +-9 deg (reach 141.3 vs 140.1)
MESHES = [('driver', 'idler 1'), ('idler 1', 'idler 2'), ('idler 2', 'wheel')]
RATIO = GN['driver'] / GN['wheel']              # 3.0
K = RATIO * (UW_D / 2) / WHEEL_R                # 1.5
UW_TREAD = (-42.0, -22.0)                       # 20 wide on the lane centre (-32), 7 off each rib
UW_STEMS = [(-68.2, UW_TREAD[0]), (UW_TREAD[1], 4.1)]   # Ø14 stems, wheel shaft to the v5 noses
UW_STEM_D = 14.0
EAR_R0 = 112.0                                  # ear from inside the side walls (r 120 / 121.5) out to the lobe
# Guide stop moves 10 deg back round the flywheel axis. The chain is nearly straight, so idler 2 can't leave r 106 /
# 74 deg, and the v5 groove (hood 15..65 deg at r 110) runs into it at alpha -40/-45 (Fusion sweep). At PIN_TH 10 the
# groove is 5..55 deg; the pin is pressed in the -x plate, so the plate hole and boss move with it.
PIN_TH = 10.0
GUIDE_PIN = polar(PIN_R, PIN_TH)

# ---------------- gear case (hood-mounted cover) and the hood growth that backs it ----------------
COVER_FACE = (-90.5 - FACE_E, -88.9 - FACE_E)   # 1.6 face; 1.4 to the plate. The idler pin ends sit in its PIN_SEATs
COVER_WALL = (COVER_FACE[1], SIDE_M[0])         # 2.0 wall standing on the hood -x face (-80.3)
COVER_GAP, COVER_T = 1.5, 2.0                   # tip to wall, wall thickness
COVER_HOLE_D = 13.0                             # round the Ø10 flywheel spacer (spins): 1.5 radial
COVER_SCREW = 'ISO 7380 M3x25 button'          # head (Ø5.7 x 1.65) floats in the Ø6.5 x 1.7 recess, so the screws
COVER_BOSS_D, COVER_SCREW_D, COVER_CSK = 8.0, 3.7, (6.5, 1.7)   # only clamp: the two idler pins locate the case
                                                # (PIN_SEAT). Bearing face -98.8, tip -73.8: through the whole 5.7
                                                # insert, 1.5 short of the Ø4 x 8 hole floor. Countersunk heads would
                                                # centre in their holes and fight the pins.
PIN_SEAT = (12.0, 1.6, 8.05, 0.6)               # idler pin-end support on the case: boss Ø12 x 1.6 on the inner face
                                                # (-98.9..-97.3, 0.5 to the clip), pocket Ø8.05 to 0.6 off the outer face.
PIN_SLOT = 8.5                                  # idler 1 is the round datum (ream Ø8.00-8.03, zero gap is what keeps Km
                                                # near 1.3-1.5); idler 2 is an 8.05 x 8.5 slot along the idler 1 -> 2
                                                # line, so pin-spacing error can't force the case. 0.5x45 lead-ins.
                                                # Ø3.7 screw holes give the pins the location, not the screws.
COVER_BOSSES = [(-8.85, 38.09), (31.67, 22.94), (5.70, 81.81), (44.63, 73.27), (31.44, 134.33), (59.61, 116.77)]
INSERT_HOLE = (4.0, 8.0)                        # Ø4 x 8 deep from the hood -x face (2.8 of wall left)
SIDE_TH_M = (-2.0, 90.0)                        # -x wall sector to 90 deg (was 86)
HOOD_GROW = [(20.0, 90.0, 86.0, 110.0),         # idler 1 flank, full wall thickness: r0, r1, deg0, deg1
             (118.0, 143.0, 57.0, 90.0)]        # idler 2 / bosses S4, S5 flank
DRIVER_RING = (20.0, 36.2, 3.0)                 # full-circle ring r 20..36.2 behind the driver, x -80.3..-77.3
UW_LOBE_D = 32.0                                # wheel lobe and ear 32 wide (was 24): backs the 14T part of the case


def cover_circles(extra):
    """(centre, radius) per gear: tip + extra."""
    return [(G_C[n], _ra(n) + extra) for n in ('driver', 'idler 1', 'idler 2', 'wheel')]


def _rp(n):
    return GM * n / 2


def _ra(role):
    return GM * (GN[role] / 2 + 1 + GSHIFT[role])


def _rf(role):
    return GM * (GN[role] / 2 - 1.25 + GSHIFT[role])


def _cd(a, b):
    """Centre distance: the shifts on every mesh sum to zero, so it is the standard one plus play."""
    assert abs(GSHIFT[a] + GSHIFT[b]) < 1e-9, f'{a}-{b} shifts do not sum to zero'
    return _rp(GN[a]) + _rp(GN[b]) + CD_PLAY


G_C = {'driver': (0.0, 0.0), 'wheel': polar(UW_R, UW_TH)}
G_C['idler 1'] = polar(_cd('driver', 'idler 1'), IDLER1_TH)
G_C['idler 2'] = max(_inter(G_C['idler 1'], _cd('idler 1', 'idler 2'), G_C['wheel'], _cd('idler 2', 'wheel')),
                     key=lambda p: math.atan2(p[1], p[0]))       # the one further round, as v5


def _phases():
    ph = {'driver': 0.0}
    for a, b in MESHES:
        (ay, az), (by, bz) = G_C[a], G_C[b]
        th = math.atan2(bz - az, by - ay)
        pa = 2 * math.pi / GN[a]
        da = ((th - ph[a] + pa / 2) % pa) - pa / 2
        ph[b] = th + math.pi + (_rp(GN[a]) / _rp(GN[b])) * da + math.pi / GN[b]
    return ph


G_PH = _phases()


def gear_name(role):
    return f'Gear {GN[role]}T m{GM:g} {role}'


def _ear_pts(cy, cz, th, r0, w):
    """Radial strip of width w from r0 out to the lobe centre at (cy, cz), on the hood angle th."""
    u, n = (math.cos(th * D2R), math.sin(th * D2R)), (-math.sin(th * D2R), math.cos(th * D2R))
    r1 = math.hypot(cy, cz)
    return [(r0 * u[0] - w / 2 * n[0], r0 * u[1] - w / 2 * n[1]), (r1 * u[0] - w / 2 * n[0], r1 * u[1] - w / 2 * n[1]),
            (r1 * u[0] + w / 2 * n[0], r1 * u[1] + w / 2 * n[1]), (r0 * u[0] + w / 2 * n[0], r0 * u[1] + w / 2 * n[1])]


# ---------------- 2-D layout and offline checks (no Fusion) ----------------
def _top_land(role):
    """Tooth thickness at the tip circle, mm (pointed if <= 0)."""
    a0 = 20 * D2R
    n, x = GN[role], GSHIFT[role]
    R, ra = _rp(n), _ra(role)
    rb = R * math.cos(a0)
    aa = math.acos(rb / ra)
    s = math.pi * GM / 2 + 2 * x * GM * math.tan(a0)
    return 2 * ra * (s / (2 * R) + inv(a0) - inv(aa))


def _contact_ratio(a, b):
    a0 = 20 * D2R
    rba, rbb = _rp(GN[a]) * math.cos(a0), _rp(GN[b]) * math.cos(a0)
    c = _rp(GN[a]) + _rp(GN[b])                 # standard centres (shift sum 0)
    L = math.sqrt(_ra(a) ** 2 - rba ** 2) + math.sqrt(_ra(b) ** 2 - rbb ** 2) - c * math.sin(a0)
    return L / (math.pi * GM * math.cos(a0))


def _seg_dist(p, a, b):
    ax, ay, bx, by = *a, *b
    t = max(0.0, min(1.0, ((p[0] - ax) * (bx - ax) + (p[1] - ay) * (by - ay)) / ((bx - ax) ** 2 + (by - ay) ** 2)))
    return math.hypot(p[0] - ax - t * (bx - ax), p[1] - ay - t * (by - ay))


def layout_v6():
    out = [f'ratio {RATIO:.2f}, k {K:.2f}, wheel Ø{UW_D:g} at r {UW_R:.1f} / {UW_TH} deg, module {GM}']
    for n, (y, z) in G_C.items():
        out.append(f'{n:8s} {GN[n]:2d}T shift {GSHIFT[n]:+.2f} ({y:8.3f}, {z:8.3f}) r {math.hypot(y, z):7.3f} '
                   f'at {math.degrees(math.atan2(z, y)):6.2f} deg  tip r {_ra(n):.3f} root r {_rf(n):.3f} '
                   f'top land {_top_land(n):.2f}')
    for a, b in MESHES:
        out.append(f'{a} - {b}: {math.dist(G_C[a], G_C[b]):.3f} (pitch sum {_rp(GN[a]) + _rp(GN[b]):.2f}) '
                   f'tip-root clearance {math.dist(G_C[a], G_C[b]) - _ra(a) - _rf(b):.3f} / '
                   f'{math.dist(G_C[a], G_C[b]) - _ra(b) - _rf(a):.3f}  contact ratio {_contact_ratio(a, b):.2f}')
    reach = sum(_cd(a, b) for a, b in MESHES)
    out.append(f'train reach {reach:.2f} vs span {UW_R:.2f}: slack {reach - UW_R:.2f}')
    return '\n'.join(out)


def check_layout_v6():
    """Offline 2-D checks: non-adjacent gears, the 14T undercut, pins in the wall, guide pin, tyre vs ribs and liner,
    the ear vs the servo pinion over the hood travel."""
    out = []
    xmin = 1 - GN['wheel'] * math.sin(20 * D2R) ** 2 / 2
    out.append(f'14T undercut: needs shift >= {xmin:.3f}, has {GSHIFT["wheel"]:+.2f}')
    for a, b in (('driver', 'idler 2'), ('driver', 'wheel'), ('idler 1', 'wheel')):
        out.append(f'non-adjacent {a} / {b}: tip-to-tip {math.dist(G_C[a], G_C[b]) - _ra(a) - _ra(b):.2f}')
    for n in ('idler 1', 'idler 2'):
        r = math.hypot(*G_C[n])
        out.append(f'{n} pin Ø8 at r {r:.1f}: wall r {SIDE_R_M} leaves {SIDE_R_M - r - 4:.1f}; '
                   f'angle {math.degrees(math.atan2(G_C[n][1], G_C[n][0])):.1f} in wall {SIDE_TH_M}')
    # guide pin rides the groove at r PIN_R, hood-frame angle PIN_TH - alpha
    worst = min((math.dist(G_C['idler 2'], polar(PIN_R, PIN_TH - al)) - _ra('idler 2') - PIN_D / 2, al)
                for al in range(int(HOOD_LIMITS[0]), int(HOOD_LIMITS[1]) + 1))
    out.append(f'idler 2 tip to guide pin: {worst[0]:.1f} at alpha {worst[1]}')
    wc = G_C['wheel']
    for nm, r, t in (('rib corner', RIB_R, LINER_TH[1]), ('liner outer corner', LINER_R_OUT, LINER_TH[1]),
                     ('liner inner corner', LINER_R_IN, LINER_TH[1])):
        d = math.dist(wc, polar(r, t)) - UW_D / 2
        x_note = ' (tyre x -42..-22 is between the ribs)' if nm == 'rib corner' else ''
        out.append(f'Ø{UW_D:g} rim to {nm} (r {r}, {t} deg): {d:+.2f}{x_note}')
    stem_r = UW_R - UW_STEM_D / 2
    out.append(f'stems Ø{UW_STEM_D:g} reach down to r {stem_r:.1f} vs ribs r {RIB_R} (x overlap): {stem_r - RIB_R:+.1f}')
    # +x ear/lobe vs the servo pinion (fixed), hood frame rotated by alpha either way round
    ear = _ear_pts(*wc, UW_TH, EAR_R0, UW_LOBE_D)
    worst = 1e9
    for al in range(int(HOOD_LIMITS[0]), int(HOOD_LIMITS[1]) + 1):
        for sgn in (1, -1):
            c, s = math.cos(sgn * al * D2R), math.sin(sgn * al * D2R)
            p = (PIN_C[0] * c + PIN_C[1] * s, -PIN_C[0] * s + PIN_C[1] * c)   # pinion in the hood frame
            dl = math.dist(p, wc) - UW_LOBE_D / 2
            de = min(_seg_dist(p, ear[i], ear[(i + 1) % 4]) for i in range(4))
            worst = min(worst, dl, de)
    out.append(f'+x lobe/ear to servo pinion centre (either alpha sign): {worst:.1f} vs pinion tip r {PINION_R + MOD:.1f}')
    out.append(f'hood outer reach: lobe r {UW_R + UW_LOBE_D / 2:.1f}, wheel rim r {UW_R + UW_D / 2:.1f}, '
               f'14T tip r {UW_R + _ra("wheel"):.1f}')
    return '\n'.join(out)


def _hood_face_has(p):
    """True if hood-frame point p (y, z) is backed by hood material on the -x face plane (x -80.3)."""
    r, t = math.hypot(*p), math.degrees(math.atan2(p[1], p[0]))
    if r <= DRIVER_RING[1]:
        return True                                          # hub + driver ring
    if r <= SIDE_R_M and SIDE_TH_M[0] <= t <= SIDE_TH_M[1]:
        return True
    if any(r0 <= r <= r1 and a0 <= t <= a1 for r0, r1, a0, a1 in HOOD_GROW):
        return True
    wc = G_C['wheel']
    if math.dist(p, wc) <= UW_LOBE_D / 2:
        return True
    u = (math.cos(UW_TH * D2R), math.sin(UW_TH * D2R))
    along, across = p[0] * u[0] + p[1] * u[1], -p[0] * u[1] + p[1] * u[0]
    return EAR_R0 <= along <= UW_R and abs(across) <= UW_LOBE_D / 2


def _case_dist(p):
    """Distance from p to the case footprint (outer circles + bosses); <= 0 inside."""
    shapes = cover_circles(COVER_GAP + COVER_T) + [(b, COVER_BOSS_D / 2) for b in COVER_BOSSES]
    return min(math.dist(p, c) - r for c, r in shapes)


def check_cover_v6():
    """Offline: case backed by the hood face from +x, boss and wall clearances to the teeth, and in-plane clearance
    of the case to every fixed part that crosses its x range over the hood travel."""
    out = []
    outer = cover_circles(COVER_GAP + COVER_T)
    ys = [c[0] - r for c, r in outer] + [c[0] + r for c, r in outer]
    zs = [c[1] - r for c, r in outer] + [c[1] + r for c, r in outer]
    pts = [(y / 2, z / 2) for y in range(int(2 * min(ys)) - 2, int(2 * max(ys)) + 3)
           for z in range(int(2 * min(zs)) - 2, int(2 * max(zs)) + 3)]
    inside = [p for p in pts if _case_dist(p) <= 0]
    bare = [p for p in inside if not _hood_face_has(p)]
    out.append(f'case footprint {len(inside)} pts at 0.5 mm: {len(bare)} not backed by the hood face'
               + (f' (e.g. {bare[:4]})' if bare else ''))
    out.append(f'case span y {min(ys):.1f}..{max(ys):.1f}, z {min(zs):.1f}..{max(zs):.1f}')
    for i, b in enumerate(COVER_BOSSES):
        cl = min(math.dist(b, G_C[n]) - COVER_BOSS_D / 2 - _ra(n) for n in G_C)
        out.append(f'boss S{i} {b}: clearance to nearest tooth tip {cl:.2f}')
        assert cl >= COVER_GAP - 0.05, f'boss S{i} is in the gear cavity: re-derive COVER_BOSSES from G_C'
    # fixed parts crossing the case x range, world (y, z, radius); hood frame = world rotated by -alpha
    fixed = [('guide pin', GUIDE_PIN, PIN_D / 2), ('feed spacer', (33.5, -63.73), 5.0),
             ('front standoff', (-42.0, -45.0), 6.93), ('rear standoff', (130.53, -39.0), 6.93),
             ('flywheel spacer (inside the hole)', (0.0, 0.0), 5.0)]
    for nm, (wy, wz), rr in fixed:
        worst = (1e9, 0)
        for al in range(int(HOOD_LIMITS[0]), int(HOOD_LIMITS[1]) + 1):
            c, s = math.cos(-al * D2R), math.sin(-al * D2R)
            p = (wy * c - wz * s, wy * s + wz * c)
            d = (COVER_HOLE_D / 2 - rr) if nm.startswith('flywheel') else _case_dist(p) - rr
            worst = min(worst, (d, al))
        out.append(f'case to {nm}: {worst[0]:.2f} at alpha {worst[1]}')
    return '\n'.join(out)


if not FUSION:
    print(layout_v6())
    print(check_layout_v6())
    print(check_cover_v6())

# ---------------- Fusion builders (v6 overrides) ----------------
if FUSION:
    G_PH = _phases()
    # the -x frame moved FRAME_E further out (build_v5 applied DELTA 20.9); fix the absolute x values that don't follow
    SLEEVE_COLLAR = (4.0 - FRAME_E, 14.5 - FRAME_E, 41.0, 37.95)   # 10.5 on the motor body again (motor ends 1.6)
    SLEEVE_END = (SLEEVE_COLLAR[1], PLATE_PX[0], 41.0, 30.0)
    # Ø4 x 30 dowel, 6.9 into the plate and boss. The free length to the groove grew 10 mm with FACE_E, so the embed
    # grows 2 to keep the plate socket pressure at the v5 level (about 32 MPa at the 38 N stop load, 4.9 would be 61).
    GUIDE_PIN_X = (PLATE_MX[1] - 6.9, -78.8)
    PIN_BOSS_H = 4.0                                                # outward boss to -109.9: keeps a 1.1 floor
    # FACE_W gears: the gear plane grows -x from the hood face side; the -x stack (pins, clips, shaft ends) follows it
    GEAR_X = (-81.0 - FACE_W, -81.0)                                # -96..-81
    SPACERS[2] = (BRG_SIDE_M[1], GEAR_X[0])                        # side bearing to driver (build_v5 used -86)
    # Ø8 x 26.9: still 7.8 pressed in the wall, and 2.1 into the case pocket (PIN_SEAT), 0.5 short of its floor so
    # pin length and press depth can't bottom it. Supported at both ends, so the 15 mm face doesn't tilt on an overhang.
    IDLER_PIN_X = (COVER_FACE[0] + PIN_SEAT[3] + 0.5, -72.5)
    IDLER_BRG2_X = (GEAR_X[0] + 0.5, GEAR_X[0] + 4.5)               # 2nd MR148ZZ in a pocket open to the outboard face
    # Ø10 x 0.4 outboard shim against the clip: 0.2 end play to the outboard inner race. Wall, shim 0.7, bearing, web 6.5,
    # bearing and a 0.6 shim would fill the 15.8 between wall and clip exactly, so the clip might not seat. Choose
    # 0.3-0.5 at assembly for 0.1-0.3 play.
    IDLER_SHIM_OUT = (GEAR_X[0] - 0.1, GEAR_X[0] + 0.3)
    IDLER_CLIP = (-86.8 - FACE_E, -86.1 - FACE_E)
    UW_SHAFT = (-87.6 - FACE_E, 17.4)                               # 8 mm REX, 115 long
    UW_CLIPS = [(-86.8 - FACE_E, -86.0 - FACE_E), UW_CLIPS[1]]

    def guard():
        if not design.attributes.itemByName('sv6', 'doc'):
            raise RuntimeError(f'active document "{app.activeDocument.name}" is not the v6 build; activate it first')

    def new_doc_v6():
        global design, root
        app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
        des = adsk.fusion.Design.cast(app.activeProduct)
        des.designType = adsk.fusion.DesignTypes.ParametricDesignType
        des.designIntent = adsk.fusion.DesignIntentTypes.HybridDesignIntentType
        des.attributes.add('sv6', 'doc', '1')
        design, root = des, des.rootComponent
        print('new v6 document', app.activeDocument.name)

    def build_plates_v6():
        """build_plates_v4; its -x extent check assumes the pegs (2.3) are the outermost feature, but the PIN_BOSS_H
        4.0 dowel boss now reaches further (it sits clear of the channel: 0 overlap in Fusion)."""
        global expect_x
        orig = expect_x

        def ex(b, lo, hi):
            orig(b, min(lo, PLATE_MX[0] - PIN_BOSS_H) if b.name == 'Side plate -x' else lo, hi)
        expect_x = ex
        try:
            build_plates_v4()
        finally:
            expect_x = orig

    def build_flywheel_v6():
        build_flywheel_v4()
        comp = occ_by_name('Flywheel').component
        shaft = [b for b in comp.bRepBodies if b.name.startswith('Shaft')][0]
        rex_flats(comp, shaft, *SHAFT_X, 0, 0)
        d = gear_body(comp, 'driver', REX_BORE_D, gear_name('driver') + ' (PA12-CF/POM, REX bore, -0.25 shift)')
        add_ring(comp, d, *DRIVER_BOSS, BOSS_D, REX_BORE_D)
        rex_bore(comp, d, GEAR_X[0], DRIVER_BOSS[1], 0, 0)

    # ---- hood in two prints (user's ask, 2026-12-07; design panel pick) ----
    # The one-piece hood printed -x face down with the whole +x plate and sector on supports over the open lane. Now:
    #   'Hood wall (printed)'  the -x side, x -80.3..-69.5: prints -x face down as before, 10.8 tall.
    #   'Hood body (printed)'  liner, ribs, +x plate and sector, x -69.5..16.3: prints +x face down, 85.8 tall, no
    #                          support (ribs get 45 deg gussets, the joint blocks a 45 deg flare).
    # Joint: 4 x ISO 4762 M3x14 through Ø3.5 holes in wall tabs into M3 heat-set inserts (Ø4 x 8) in blocks that stand on
    # rib 1. The block end faces seat on the wall; the liner end stands 0.2 clear so it can't rock the seat. No dowels:
    # assemble on two Ø8 rods through all 8 bearings (pivot and upper wheel), tighten, then fit the real shafts - the
    # shafts set coaxiality, the clearance holes leave ~0.25 radial room for it. Seam is 23 mm off the ball patch.
    SIDE_P = (5.5, 16.3)              # +x plate 0.8 thicker so the plate, lobe and sector share one flat bed face
    RING_X = (5.5, 16.3)              # sector trimmed from 17.5; still covers the pinion face (x 12..16)
    FACE_P_OUT = (2.1, 0.6, None)     # flush hook in a 2.1 counterbore (face on the bed): floor 14.2, catch 15.8 as v6
    JOINT_R, JOINT_TH = 121.0, (8.0, 23.0, 38.0, 53.0)
    BLOCK_R, BLOCK_HALF, TAB_HALF = (119.5, 126.0), 3.3, 5.0   # r <= 126: backstop corner r 128.6, standoff r 129.3
    BLOCK_X = (SIDE_M[1], RIB_X[0][0])                          # -69.5..-53, on rib 1
    LINER_RELIEF, RIB_GUSSET = 0.2, 4.0
    JOINT_CLR_D, JOINT_CB = 3.5, (6.4, 3.3)                     # head Ø5.5 x 3 sits 0.3 under the -x face
    JOINT_SCREW = 'ISO 4762 M3x14'

    def _band(s, r0, r1, t0, t1, n=12):
        poly(s, arc_pts(0, 0, r1, t0 * D2R, t1 * D2R, n) + arc_pts(0, 0, r0, t1 * D2R, t0 * D2R, n))

    def build_hood_v6():
        """Hood as two prints (wall + body, see above), ears out to the r 140.1 wheel lobes."""
        guard()
        comp = get_comp('Hood')
        wy, wz = G_C['wheel']
        ear = _ear_pts(wy, wz, UW_TH, EAR_R0, UW_LOBE_D)
        lobe = lambda s: (circle(s, wy, wz, UW_LOBE_D), poly(s, ear))
        joints = [polar(JOINT_R, t) for t in JOINT_TH]
        # -- wall: the -x side
        a0m, a1m = SIDE_TH_M[0] * D2R, SIDE_TH_M[1] * D2R
        s = sketch_at(comp, SIDE_M[0])
        poly(s, arc_pts(0, 0, HUB_R, a1m, a0m + 2 * math.pi, 48) + arc_pts(0, 0, SIDE_R_M, a0m, a1m, 60))
        wall = ext_op(comp, s, SIDE_M[1] - SIDE_M[0], NEW, name='Hood wall (printed)')
        join(comp, wall, *SIDE_M, lobe)
        for r0, r1, d0, d1 in HOOD_GROW:                       # in-plane growth that backs the gear case
            join(comp, wall, *SIDE_M, lambda s: poly(s, arc_pts(0, 0, r1, d0 * D2R, d1 * D2R, 24) +
                                                     arc_pts(0, 0, r0, d1 * D2R, d0 * D2R, 24)))
        join(comp, wall, SIDE_M[0], SIDE_M[0] + DRIVER_RING[2],
             lambda s: (circle(s, 0, 0, 2 * DRIVER_RING[1]), circle(s, 0, 0, 2 * DRIVER_RING[0])), annulus)
        join(comp, wall, *SIDE_M, lambda s: [_band(s, *BLOCK_R, t - TAB_HALF, t + TAB_HALF) for t in JOINT_TH])
        # -- body: liner, ribs, +x plate, sector
        a0, a1 = LINER_TH[0] * D2R, LINER_TH[1] * D2R
        inner = []
        for i in range(61):
            t = a0 + (a1 - a0) * i / 60
            f = min(1.0, (t - a0) / (LEAD_DEG * D2R))
            f = f * f * (3 - 2 * f)
            r = (LINER_R_OUT - 0.6) + (LINER_R_IN - (LINER_R_OUT - 0.6)) * f
            inner.append((r * math.cos(t), r * math.sin(t)))
        s = sketch_at(comp, LANE[0] + LINER_RELIEF)
        poly(s, inner + arc_pts(0, 0, LINER_R_OUT, a1, a0, 60))
        body = ext_op(comp, s, LANE[1] - LANE[0] - LINER_RELIEF, NEW, name='Hood body (printed)')
        join(comp, body, *SIDE_P, lambda s: poly(s, hood_side_pts(SIDE_R_P)))
        join(comp, body, *SIDE_P, lobe)
        for x0, x1 in RIB_X:
            join(comp, body, x0, x1, lambda s: poly(s, arc_pts(0, 0, LINER_R_OUT - 0.5, a0, a1, 48) +
                                                    arc_pts(0, 0, RIB_R, a1, a0, 48)))
            ridge(comp, body, [(x1, RIB_R), (x1 + RIB_GUSSET, LINER_R_OUT - 0.5), (x1, LINER_R_OUT - 0.5)],
                  LINER_TH[0], LINER_TH[1])                    # 45 deg under the rib, printed +x face down
        centres = [(PINION_TH + 360.0 / SECTOR_N * k) * D2R for k in SECTOR_K]
        pts, rf, _ = gear_pts(0, 0, SECTOR_R, SECTOR_N, centres)
        half = math.pi / SECTOR_N
        t0, t1 = centres[0] - half, centres[-1] + half
        outline = [(SECTOR_R_IN * math.cos(t0), SECTOR_R_IN * math.sin(t0)), (rf * math.cos(t0), rf * math.sin(t0))]
        outline += pts + [(rf * math.cos(t1), rf * math.sin(t1))]
        outline += arc_pts(0, 0, SECTOR_R_IN, t1, t0, 24)[:-1]
        join(comp, body, *RING_X, lambda s: poly(s, outline))
        join(comp, body, *BLOCK_X, lambda s: [_band(s, *BLOCK_R, t - BLOCK_HALF, t + BLOCK_HALF) for t in JOINT_TH])
        for t in JOINT_TH:                                     # 45 deg flare from rib 1 (r 124) out to the block (126)
            ridge(comp, body, [(BLOCK_X[1], BLOCK_R[1]), (BLOCK_X[1] + 2.0, RIB_R), (BLOCK_X[1], RIB_R)],
                  t - BLOCK_HALF, t + BLOCK_HALF)
        one_body(comp, 2)
        # -- wall features
        g0 = (PIN_TH - HOOD_LIMITS[1]) * D2R + GROOVE_END
        g1 = (PIN_TH - HOOD_LIMITS[0]) * D2R - GROOVE_END
        gpts = arc_pts(0, 0, PIN_R - GROOVE_W / 2, g0, g1, 40)
        gpts += arc_pts(PIN_R * math.cos(g1), PIN_R * math.sin(g1), GROOVE_W / 2, g1 + math.pi, g1, 8)[1:]
        gpts += arc_pts(0, 0, PIN_R + GROOVE_W / 2, g1, g0, 40)[1:]
        gpts += arc_pts(PIN_R * math.cos(g0), PIN_R * math.sin(g0), GROOVE_W / 2, g0, g0 - math.pi, 8)[1:-1]
        cut(comp, wall, SIDE_M[0], SIDE_M[0] + GROOVE_D, lambda s: poly(s, gpts),
            pick=lambda p: p.areaProperties().area * 100 < 1000)
        for n in ('idler 1', 'idler 2'):
            cut(comp, wall, SIDE_M[0], IDLER_PIN_X[1], lambda s: circle(s, *G_C[n], 8.0))
        cut(comp, wall, SIDE_M[0], SIDE_M[0] + INSERT_HOLE[1],
            lambda s: [circle(s, by, bz, INSERT_HOLE[0]) for by, bz in COVER_BOSSES])   # M3 heat-set inserts
        cut(comp, wall, *SIDE_M, lambda s: [circle(s, y, z, JOINT_CLR_D) for y, z in joints])
        cut(comp, wall, SIDE_M[0], SIDE_M[0] + JOINT_CB[1], lambda s: [circle(s, y, z, JOINT_CB[0]) for y, z in joints])
        cut(comp, body, BLOCK_X[0], BLOCK_X[0] + INSERT_HOLE[1],
            lambda s: [circle(s, y, z, INSERT_HOLE[0]) for y, z in joints])
        snap_seat(comp, wall, SIDE_M[0], SIDE_M[1], SEAT_D, FACE_M_BED, FACE_M_LANE)
        snap_seat(comp, body, SIDE_P[0], SIDE_P[1], SEAT_D, FACE_P_LANE, FACE_P_OUT)
        snap_seat(comp, wall, SIDE_M[0], SIDE_M[1], SEAT_D, FACE_M_BED, FACE_M_LANE, wy, wz)
        snap_seat(comp, body, SIDE_P[0], SIDE_P[1], SEAT_D, FACE_P_LANE, FACE_P_OUT, wy, wz)
        one_body(comp, 2)
        expect_x(wall, SIDE_M[0], SIDE_M[1] + FACE_M_LANE[1] + FACE_M_LANE[2])   # lane hooks stand 0.8 proud
        expect_x(body, SIDE_M[1], SIDE_P[1])
        for spec, n in zip(BRG_HOOD, 'ABCD'):
            bearing(comp, spec, f'Bearing 1611-0514-4008 hood {n}')
        one_body(comp, 6)
        head = SIDE_M[0] + JOINT_CB[1] - 3.0                   # Ø5.5 x 3 head, 0.3 under the face
        for i, (y, z) in enumerate(joints):
            sc = ring_body(comp, head, head + 3.0, 5.5, None, f'Screw {JOINT_SCREW} hood joint {i + 1} (+ M3 insert)', y, z)
            join(comp, sc, head + 3.0, head + 17.0, lambda s: circle(s, y, z, 3.0))
        one_body(comp, 10)
        build_upper_v6(comp)
        build_cover_v6(comp)

    def build_cover_v6(comp):
        """Printed gear case: union of tip+3.5 circles and the six bosses, cavity tip+1.5, face 1.6, Ø13 spacer hole."""
        outer = cover_circles(COVER_GAP + COVER_T)
        n_before = comp.bRepBodies.count
        s = sketch_at(comp, COVER_FACE[0])
        for (cy, cz), r in outer:
            circle(s, cy, cz, 2 * r)
        for by, bz in COVER_BOSSES:
            circle(s, by, bz, COVER_BOSS_D)
        c = ext_op(comp, s, COVER_WALL[1] - COVER_FACE[0], NEW, pick=lambda p: True,
                   name=f'Cover, gear train (printed, 6x {COVER_SCREW.split(" ", 2)[2]})')
        if comp.bRepBodies.count != n_before + 1:              # the case must come out as one body
            raise RuntimeError(f'case extruded into {comp.bRepBodies.count - n_before} bodies')
        cut(comp, c, COVER_WALL[0], COVER_WALL[1],
            lambda s: [circle(s, cy, cz, 2 * r) for (cy, cz), r in cover_circles(COVER_GAP)])
        idl = [G_C[n] for n in ('idler 1', 'idler 2')]
        join(comp, c, COVER_FACE[1], COVER_FACE[1] + PIN_SEAT[1],      # pin-end seats (also locate the case)
             lambda s: [circle(s, y, z, PIN_SEAT[0]) for y, z in idl])
        (y1, z1), (y2, z2) = idl
        L = math.hypot(y2 - y1, z2 - z1)
        cut(comp, c, COVER_FACE[0] + PIN_SEAT[3], COVER_FACE[1] + PIN_SEAT[1],
            lambda s: [circle(s, y1, z1, PIN_SEAT[2]),                       # idler 1: round datum
                       slot(s, (y2, z2), ((y2 - y1) / L, (z2 - z1) / L),     # idler 2: slot along the pin line
                            (PIN_SLOT - PIN_SEAT[2]) / 2, PIN_SEAT[2], n=16)])
        cut(comp, c, COVER_FACE[0], COVER_FACE[1], lambda s: circle(s, 0, 0, COVER_HOLE_D))
        cut(comp, c, COVER_FACE[0], COVER_WALL[1],
            lambda s: [circle(s, by, bz, COVER_SCREW_D) for by, bz in COVER_BOSSES])
        cut(comp, c, COVER_FACE[0], COVER_FACE[0] + COVER_CSK[1],
            lambda s: [circle(s, by, bz, COVER_CSK[0]) for by, bz in COVER_BOSSES])   # head recess (csk drawn as cbore)
        expect_x(c, COVER_FACE[0], COVER_WALL[1])
        return c

    def cover_check_v6():
        """Case against every other hood body (static, so overlap must be 0) and its closest approaches."""
        mm = app.measureManager
        cov = _hb('Cover, gear train')
        rows = []
        for b in _desc(occ_by_name('Hood')):
            if b == cov:
                continue
            v = _vol(cov, b)
            d = mm.measureMinimumDistance(cov, b).value * 10
            if v > 0.001 or d < 3.0:
                rows.append((d, v, b.name))
        for d, v, n in sorted(rows):
            print(f'  {d:5.2f} mm  overlap {v:.3f} mm3  {n}')
        print('case volume cm3', round(cov.physicalProperties.volume, 1), 'span', span(cov))

    def build_upper_v6(comp):
        wy, wz = G_C['wheel']
        sh = ring_body(comp, *UW_SHAFT, 8.0, None, f'Shaft 8mm REX upper {UW_SHAFT[1] - UW_SHAFT[0]:g} mm', wy, wz)
        rex_flats(comp, sh, *UW_SHAFT, wy, wz)
        w = ring_body(comp, *UW_TREAD, UW_D, REX_BORE_D, f'Upper wheel Ø{UW_D:g} (printed hub, TPU tread)', wy, wz)
        for x0, x1 in UW_STEMS:
            add_ring(comp, w, x0, x1, UW_STEM_D, REX_BORE_D, wy, wz)
        for x0, x1 in UW_NOSES:
            add_ring(comp, w, x0, x1, 10.0, REX_BORE_D, wy, wz)
        rex_bore(comp, w, UW_NOSES[0][0], UW_NOSES[1][1], wy, wz)
        for spec, n in zip(UW_BRG, ('-x A', '-x B', '+x A', '+x B')):
            bearing_at(comp, spec, f'Bearing 1611-0514-4008 upper {n}', wy, wz)
        for x0, x1 in UW_CLIPS:
            ring_body(comp, x0, x1, 11.8, 8.0, 'E-clip 2106 8mm REX upper', wy, wz)
        g = gear_body(comp, 'wheel', REX_BORE_D, gear_name('wheel') + ' (+0.25 shift, machined or PA12-CF 100%)')
        add_ring(comp, g, *DRIVER_BOSS, BOSS_D, REX_BORE_D, wy, wz)
        rex_bore(comp, g, GEAR_X[0], DRIVER_BOSS[1], wy, wz)
        for n in ('idler 1', 'idler 2'):
            cy, cz = G_C[n]
            ig = gear_body(comp, n, 12.0, gear_name(n) + f' ({GSHIFT[n]:+.2f} shift, PA12-CF/POM)')
            cut(comp, ig, *IDLER_BRG_X, lambda s: circle(s, cy, cz, 14.0))
            cut(comp, ig, GEAR_X[0], IDLER_BRG2_X[1], lambda s: circle(s, cy, cz, 14.0))   # open to the outboard face
            ring_body(comp, *IDLER_BRG_X, 14.0, 8.0, f'Bearing MR148ZZ 8x14x4 {n}', cy, cz)
            ring_body(comp, *IDLER_BRG2_X, 14.0, 8.0, f'Bearing MR148ZZ 8x14x4 {n} outboard', cy, cz)
            ring_body(comp, *IDLER_PIN_X, 8.0, None,
                      f'Pin Ø8x{IDLER_PIN_X[1] - IDLER_PIN_X[0]:g} silver steel, grooved {n}', cy, cz)
            ring_body(comp, *IDLER_SHIM_IN, 10.0, 8.0, f'Shim Ø10x0.7 {n} (steel)', cy, cz)
            ring_body(comp, *IDLER_SHIM_OUT, 10.0, 8.0,
                      f'Shim Ø10x{IDLER_SHIM_OUT[1] - IDLER_SHIM_OUT[0]:.1f} {n} (steel)', cy, cz)
            ring_body(comp, *IDLER_CLIP, 13.0, 8.0, f'E-clip Ø8 pin {n}', cy, cz)

    BUILD_ORDER_V6 = ['build_frame_v4', 'build_plates_v6','build_flywheel_v6', 'build_feed_wheel_v4', 'build_drive_v5',
                      'build_hood_v6', 'build_pinion_v4', 'build_servo_v4', 'build_block_v4', 'build_backstop_v4',
                      'build_tie_v5', 'build_screws_v4', 'build_coupons_v5']

    def build_all_v6(names=None):
        """All builders, or a slice of BUILD_ORDER_V6 (to keep each Fusion call short)."""
        guard()
        if names is None:
            _cleanup_motion()
        for n in names or BUILD_ORDER_V6:
            print('--', n)
            globals()[n]()
        split_v6()
        print(layout_v6())

    # ---- cover and gears as their own sub-components (user's pick, 2026-12-07) ----
    # Nested, so the case and the hood gears ride with the Hood occurrence and the driver with the Flywheel; the hood
    # gears get revolute joints to the Hood, motion-linked to the flywheel joint (build_motion_v6).
    SPLIT_V6 = [('Hood', 'Cover, gear train', 'Gear Case'),
                ('Hood', gear_name('idler 1'), 'Gear Idler 1 33T'),
                ('Hood', gear_name('idler 2'), 'Gear Idler 2 33T'),
                ('Hood', gear_name('wheel'), 'Gear Wheel 14T'),
                ('Flywheel', gear_name('driver'), 'Gear Driver 42T')]

    def _desc(occ):
        """Bodies of an occurrence and of all its sub-occurrences (proxies in the occurrence's context)."""
        out = list(occ.bRepBodies)
        for c in occ.childOccurrences:
            out += _desc(c)
        return out

    def _bodies():
        """build_v3's _bodies, but nested sub-components count under their top-level component's name."""
        out = []
        for o in root.occurrences:
            if o.component.name.startswith('REF') or not o.isLightBulbOn:
                continue
            out += [(o.component.name, b) for b in _desc(o)]
        return out

    def _hb(name):
        return [b for b in _desc(occ_by_name('Hood')) if b.name.startswith(name)][0]

    def _child(parent, comp_name):
        for c in occ_by_name(parent).childOccurrences:
            if c.component.name == comp_name:
                return c
        return None

    def split_v6():
        """Move the case and each gear body into its own sub-component. Skips any already split (idempotent); a
        rebuilt Hood or Flywheel starts from a fresh occurrence, so stale sub-components go with it."""
        for parent, prefix, comp_name in SPLIT_V6:
            po = occ_by_name(parent)
            if not po:
                continue
            hits = [b for b in po.component.bRepBodies if b.name.startswith(prefix)]
            if not hits:
                continue
            n0 = po.component.occurrences.count
            hits[0].createComponent()
            if po.component.occurrences.count != n0 + 1:
                raise RuntimeError(f'{prefix}: createComponent made no new occurrence')
            po.component.occurrences.item(n0).component.name = comp_name
            print('split', comp_name)

    GEAR_JOINTS_V6 = [('idler 1', 'Gear Idler 1 33T', 'SV2 Idler 1', 7.0, None),     # Ø14 bearing pocket edge at
                      ('idler 2', 'Gear Idler 2 33T', 'SV2 Idler 2', 7.0, None),     # the outboard face
                      ('wheel', 'Gear Wheel 14T', 'SV2 Wheel gear', BOSS_D / 2, DRIVER_BOSS[1])]
    UPSTREAM_V6 = {'idler 1': 'driver', 'idler 2': 'idler 1', 'wheel': 'idler 2'}

    def _gear_body(role):
        return [b for b in _bodies() if b[1].name.startswith(gear_name(role))][0][1]

    def build_motion_v6(test_deg=4.0):
        """build_motion_v5, then the three hood gears on revolute joints to the Hood, linked to the flywheel joint at
        the tooth ratio. Each link's direction is found by turning the flywheel test_deg and checking the mesh: the
        wrong direction overlaps. Links follow the flywheel only, so when the hood swings the idlers keep their angle
        relative to the hood (true rolling would add 42/33 x the hood angle)."""
        build_motion_v5()
        hood = occ_by_name('Hood')
        hc = hood.component
        for coll in (hc.motionLinks, hc.asBuiltJoints):        # Fusion files these joints under Hood, not root
            for i in range(coll.count - 1, -1, -1):
                if coll.item(i).name.startswith('SV2'):
                    coll.item(i).deleteMe()
        fly = joint(J_FLY)
        R = adsk.fusion.JointMotionTypes.RevoluteJointRotateMotionType

        def link(name, _j1, v1, gj, v2, rev):                  # root link: flywheel joint to the Hood-level joint proxy
            for i in range(root.motionLinks.count - 1, -1, -1):
                if root.motionLinks.item(i).name == name:
                    root.motionLinks.item(i).deleteMe()
            li = root.motionLinks.createInput(fly, gj)
            li.motionOne, li.motionTwo = R, R
            li.valueOne, li.valueTwo = V.createByString(v1), V.createByString(v2)
            li.isReversed = rev
            root.motionLinks.add(li).name = name

        for role, comp_name, jname, r, x in GEAR_JOINTS_V6:
            occ = _child('Hood', comp_name)
            if not occ:
                raise RuntimeError(f'{comp_name} missing: run split_v6 first')
            cy, cz = G_C[role]
            jn = _revolute(jname, occ, hood, _circ_edge_c(occ, r, GEAR_X[0] if x is None else x, cy, cz))
            gj = jn.createForAssemblyContext(hood) if jn.parentComponent != root else jn
            lname = f'SV2 {comp_name} train'

            def trial(rev):
                link(lname, J_FLY, f'{GN[role]} deg', gj, f'{GN["driver"]} deg', rev)
                fly.jointMotion.rotationValue = test_deg * D2R
                v = _vol(_gear_body(role), _gear_body(UPSTREAM_V6[role]))
                fly.jointMotion.rotationValue = 0.0
                return v

            res = {False: trial(False), True: trial(True)}   # one must mesh (~0), the other must overlap
            good = [rev for rev, v in res.items() if v < 0.05]
            if len(good) != 1:
                raise RuntimeError(f'{jname}: link test not decisive {res}')
            trial(good[0])
            print(f'{jname}: {GN["driver"]}:{GN[role]} reversed={good[0]}, overlap at fly {test_deg} deg {res}')
        print('gear motion ok')

    COLORS_V6 = {'Gear Case': (95, 100, 112)}

    def apply_colors_v6():
        apply_colors_v5()
        nylon, steel = _appearance('SV5 gear nylon', (235, 235, 225)), _appearance('SV4 steel', (190, 190, 196))
        for parent, prefix, comp_name in SPLIT_V6:
            c = _child(parent, comp_name)
            if not c:
                continue
            c.appearance = _appearance('SV6 ' + comp_name, COLORS_V6[comp_name]) if comp_name in COLORS_V6 else nylon
        print('v6 colours applied')

    def mesh_v6():
        """Overlap per mesh at alpha 0 (should be ~0), and each mesh half a tooth off (must be > 0)."""
        driver = [b for b in _desc(occ_by_name('Flywheel')) if b.name.startswith('Gear ')][0]
        g = {n: _hb(gear_name(n)) for n in ('idler 1', 'idler 2', 'wheel')}
        g['driver'] = driver
        vs = [round(_vol(g[a], g[b]), 3) for a, b in MESHES]
        probes = [round(_vol(_rot_x(g[b], 180.0 / GN[b], *G_C[b]), g[a]), 2) for a, b in MESHES]
        print('upper train mesh overlap mm3 (driver-1, 1-2, 2-wheel):', vs, '| half a tooth off:', probes)

    def sweep_v6(step=5, limit=3.0, alphas=None):
        """sweep_v5, skipping only idler 1 x driver (that pair rolls in mesh; mesh_v6 checks it)."""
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
                    if f.name == PINION_NAME or (hb.name.startswith(gear_name('idler 1'))
                                                 and f.name.startswith(gear_name('driver'))):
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

    def check_all_v6():
        guard()
        print(layout_v6())
        print(check_layout_v6())
        check_static_v4()
        mesh_v6()
        mesh_v4()
        ball_v5()

    PRINTS_V6 = [('Hood', 'Hood wall (printed)', 'hood-wall.stl'),       # -x face down
                 ('Hood', 'Hood body (printed)', 'hood-body.stl'),       # +x face down
                 ('Hood', 'Upper wheel', 'upper-wheel-hub.stl'),
                 ('Hood', 'Cover, gear train', 'gear-cover.stl'),
                 ('Hood', gear_name('idler 1'), 'gear-33T-m1p5-idler-1.stl'),
                 ('Hood', gear_name('idler 2'), 'gear-33T-m1p5-idler-2.stl'),
                 ('Hood', gear_name('wheel'), 'gear-14T-m1p5-wheel.stl'),
                 ('Flywheel', gear_name('driver'), 'gear-42T-m1p5-driver.stl')] + \
                [p for p in PRINTS_V5 if not p[1].startswith(('Hood (', 'Upper wheel', 'Gear '))]

    # ---- +x side plate as a 3 mm CO2 laser part (2026-12-07) ----
    # Through-cut only, so three printed features change (the Fusion body stays the printed version):
    #   - the 1.0 outward boss round the feed bearing goes: a DIN 988 14x20x1.0 shim ring takes its place;
    #   - the 4 pegs become Ø3.9 holes for pressed Ø4 x 6 dowel pins (3 in the plate, 3 out into the channel holes).
    #     M4 screws there were checked and rejected: at pegs 3 and 4 a button head reaches the hood (0.0-0.4 mm);
    #   - the backstop hook recesses go: the tab slots stay as cut. The +x hooks no longer latch; the bar is still
    #     trapped in x between the plates (tabs end flush at x 21.5), and the -x hooks still latch.
    LASER_PEG_HOLE = 3.9

    def laser_plate_px_v6(path=V6_DIR + r'\laser\side-plate-plus-x-3mm-v6.svg', tol_mm=0.005):
        """SVG (mm, 1:1, red 0.1 hairlines, no kerf offset) from the +x plate's inner face at x PLATE_PX[0]: exact
        circles for round holes, every other edge as a polyline within tol_mm. Seen from -x (inside)."""
        pl = [b for b in occ_by_name('Side Plates').bRepBodies if b.name == 'Side plate +x'][0]
        faces = [f for f in pl.faces if isinstance(f.geometry, adsk.core.Plane)
                 and abs(abs(f.geometry.normal.x) - 1) < 1e-6 and abs(f.pointOnFace.x * 10 - PLATE_PX[0]) < 1e-3]
        face = max(faces, key=lambda f: f.area)
        bb = face.boundingBox
        y0, z1 = bb.minPoint.y * 10, bb.maxPoint.z * 10
        W, H = (bb.maxPoint.y - bb.minPoint.y) * 10, (bb.maxPoint.z - bb.minPoint.z) * 10
        sx = lambda y, z: (y - y0, z1 - z)
        out, report = [], []
        for loop in face.loops:
            ces = list(loop.coEdges)
            g0 = ces[0].edge.geometry
            if len(ces) == 1 and isinstance(g0, adsk.core.Circle3D):
                cx, cy = sx(g0.center.y * 10, g0.center.z * 10)
                out.append(f'<circle cx="{cx:.4f}" cy="{cy:.4f}" r="{g0.radius * 10:.4f}"/>')
                report.append(('circle', round(g0.radius * 20, 3), (round(g0.center.y * 10, 2), round(g0.center.z * 10, 2))))
                continue
            pts = []
            for ce in ces:
                ev = ce.edge.evaluator
                _, p0, p1 = ev.getParameterExtents()
                _, strokes = ev.getStrokes(p0, p1, tol_mm / 10)
                q = [sx(p.y * 10, p.z * 10) for p in strokes]
                if ce.isOpposedToEdge:
                    q.reverse()
                pts += q if not pts else q[1:]
            out.append('<path d="M' + ' L'.join(f'{x:.4f},{y:.4f}' for x, y in pts) + ' Z"/>')
            report.append(('outline' if loop.isOuter else 'cutout', len(pts),
                           tuple(round(v, 1) for v in (min(p[0] for p in pts), max(p[0] for p in pts)))))
        for a, o in PEGS:
            py, pz = at(a, o)
            cx, cy = sx(py, pz)
            out.append(f'<circle cx="{cx:.4f}" cy="{cy:.4f}" r="{LASER_PEG_HOLE / 2:.4f}"/>')
            report.append(('peg pin hole', LASER_PEG_HOLE, (round(py, 2), round(pz, 2))))
        svg = (f'<svg xmlns="http://www.w3.org/2000/svg" width="{W:.3f}mm" height="{H:.3f}mm" viewBox="0 0 {W:.3f} {H:.3f}">\n'
               f'<!-- shooter v6 side plate +x, 3 mm birch ply or POM, cut lines only, 1:1 mm, no kerf offset. '
               f'Seen from inside (-x); every feature is through, so either face can go out. -->\n'
               '<g fill="none" stroke="#ff0000" stroke-width="0.1">\n' + '\n'.join(out) + '\n</g>\n</svg>\n')
        with open(path, 'w', encoding='utf-8') as fh:
            fh.write(svg)
        print(f'{path}: {W:.2f} x {H:.2f} mm')
        for r in report:
            print(' ', r)

    def export_v6(folder=V6_DIR + r'\print-v6'):
        """STLs (not yet laid flat). Every body is looked up first (sub-components included), so a missing one stops
        before any file is written."""
        guard()
        import os
        jobs = []
        for comp_name, prefix, fn in PRINTS_V6:
            hits = [b for b in _desc(occ_by_name(comp_name)) if b.name.startswith(prefix)]
            if len(hits) != 1:
                raise RuntimeError(f'{comp_name}/{prefix}: {len(hits)} bodies')
            jobs.append((hits[0], fn))
        for comp_name in ('Flywheel', 'Motor Rotor', 'Feed Wheel'):
            for b in _desc(occ_by_name(comp_name)):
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
