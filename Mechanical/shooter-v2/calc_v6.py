# Gear-strength check for shooter v6 (42-33-33-14 m1.5, Ø48 upper wheel), Lewis x Barth as review/v5/calc_v5.py
# section 9, with v5 rerun by the same code for a like-for-like comparison. Every input marked (A) is assumed.
#   py -I calc_v6.py
#
# Scope: the slip-limited shot only. The tooth force is bounded through the wheel's friction cap mu*N. A jam (wheel side
# seized) puts flywheel energy through the teeth with nothing to limit it (kN range): no gear here survives that.
#
# Two bases for tooth force / wheel force:
#   torque   = R_w / r_g: torque balance on the wheel shaft, no credit for wheel inertia. The design basis. It is the
#              rigid-body ceiling inside the cap, but not a hard one: train compliance can overshoot it (undamped
#              single-hump bound = 2 x relieved, about 1.27 x torque for v6).
#   relieved = R_w / (r_g + I_w*ratio*r_d/J_f): wheel inertia supplies part of the torque (chk_review.py form, F_f = 0).
#              Best case only: it rises if the wheel is infilled (lower I_w) or the flywheel is heavier than J_FLY.
# The v5 review (calc_v5 section 9) used 1.0 x wheel force, which is the relieved basis. v5 is rerun here at 1.50 /
# 1.03 (not bit-identical to chk_review's 1.00: this adds the 96T driver to J_f and the shaft and gear to I_w).
import math
W = lambda n: n * math.pi / 30
# ---- method and assumptions carried over from calc_v5.py ----
SIG_ALLOW = 25e6        # Pa, printed PA12-CF/POM bending fatigue (A)
IDLER_F = 0.7           # idlers bend both ways (fully reversed) -> x0.7 on the allowable (A)
KV = {'cut': 6.1, 'cast': 3.05}   # Barth (c+v)/c; 'cast' is the closer match for printed gears (A)
LEWIS = {12: .245, 13: .261, 14: .276, 15: .289, 16: .295, 17: .302, 18: .308, 19: .314, 20: .320, 21: .326, 22: .330,
         24: .337, 26: .346, 28: .353, 30: .359, 34: .371, 38: .384, 40: .389, 45: .399, 50: .408, 60: .421, 75: .434,
         100: .446}          # standard 20 deg full-depth teeth, generated (rack-cut, with root fillet)
PITCH_LIM = 10.0        # m/s plastic pitch-line limit (A)
MU_N = {'N30 mu.5': 15.0, 'N60 mu.7': 42.0}     # wheel tangential force cap mu*N: the wheel slips above it (A)
J_FLY = 2.0e-4                                  # flywheel inertia (power-sim default, A)
RHO = {'petg': 1270, 'pa12cf': 1100, 'steel': 7850}
RPMS = (0, 830, 1326, 1500, 2000, 2455, 3295)
# Profile-shift factor on Y, per shift coefficient: the lower of two independent estimates (rack-cut Lewis section sweep
# and ISO 6336-3 method C Y_Fa ratio), 2026-12-07 review. A negative shift thins the root.
SHIFT_Y = {(42, -0.25): 0.92, (33, 0.25): 1.06, (33, -0.25): 0.90, (14, 0.25): 1.13,
           (96, 0.0): 1.0, (44, 0.0): 1.0, (40, -0.1): 0.97, (16, 0.1): 1.08}
# As-drawn outline factor Y_drawn / Y_generated (generated = rack-cut, no backlash), t^2/6h section sweep with the tip
# load on the pressure line, 2026-12-07.
#   v6: gear_pts_m with fillet 0.38 (ROOT_FILLET_OVERRIDE in build_v6.py) draws the generated trochoid fillet, so the
#       only loss left is the 0.05 TOOTH_BACK backlash thinning (about 4 %).
#   v5: keeps the old sharp-root outline (radial flank below the base circle), which costs 6-37 % here. 44T is from a
#       single estimate. Before the fillet the v6 gears were 0.67-0.85 (idler 2 0.67, 14T 0.67, driver 0.75).
CAD_Y = {(42, -0.25): 0.962, (33, 0.25): 0.965, (33, -0.25): 0.964, (14, 0.25): 0.96,
         (96, 0.0): 0.94, (44, 0.0): 0.81, (40, -0.1): 0.77, (16, 0.1): 0.63}


def Y(n):
    ks = sorted(LEWIS)
    if n <= ks[0]:
        return LEWIS[ks[0]]
    for a, b in zip(ks, ks[1:]):
        if a <= n <= b:
            return LEWIS[a] + (LEWIS[b] - LEWIS[a]) * (n - a) / (b - a)
    return LEWIS[ks[-1]]


def sigma(F, b, m, y, v, kv):
    """Lewis x Barth, F in N, b and m in mm, v in m/s -> Pa."""
    return F / (b * 1e-3 * m * 1e-3 * y) * (KV[kv] + v) / KV[kv]


def disc_I(m, r_out, r_in=0.0):
    return 0.5 * m * (r_out ** 2 + r_in ** 2)


def ring_mass(L, r_out, r_in, rho):
    return math.pi * (r_out ** 2 - r_in ** 2) * L * rho


# ---- the two trains (lengths in m) ----
def train(name, m, drv, idlers, whl, R_w, b, wheel_parts, shaft_L=0.105):
    """drv, whl: (n, shift); idlers: [(n, shift), ...]; shaft_L: upper REX shaft length, m."""
    n_drv, n_whl = drv[0], whl[0]
    r_d, r_g = m * n_drv / 2e3, m * n_whl / 2e3
    ratio = n_drv / n_whl
    # wheel-side inertia: hub/tread parts (L, r_out, r_in, rho) + wheel gear + shaft (8 mm REX)
    I_w = sum(disc_I(ring_mass(L, ro, ri, rho), ro, ri) for L, ro, ri, rho in wheel_parts)
    I_w += disc_I(ring_mass(b / 1e3, r_g, 0.004125, RHO['pa12cf']), r_g, 0.004125)
    I_w += disc_I(ring_mass(shaft_L, 0.004, 0.0, RHO['steel']), 0.004)
    # flywheel side: flywheel + driver + idlers reflected (gears as solid pitch discs on a Ø12 bore, A)
    J_f = J_FLY + disc_I(ring_mass(b / 1e3, r_d, 0.004125, RHO['pa12cf']), r_d, 0.004125)
    for n_i, _ in idlers:
        r_i = m * n_i / 2e3
        J_f += disc_I(ring_mass(b / 1e3, r_i, 0.006, RHO['pa12cf']), r_i, 0.006) * (n_drv / n_i) ** 2
    frac = {'torque': R_w / r_g, 'relieved': R_w / (r_g + I_w * ratio * r_d / J_f)}
    gears = [('wheel %dT %+.2f' % whl, whl, 1.0)]
    gears += [('idler%d %dT %+.2f' % (i + 1, *g), g, IDLER_F) for i, g in enumerate(idlers)]
    gears += [('driver %dT %+.2f' % drv, drv, 1.0)]
    return dict(name=name, m=m, b=b, r_d=r_d, r_g=r_g, ratio=ratio, I_w=I_w, J_f=J_f, frac=frac, gears=gears)


def margins(t, F_w, rpm, kv, b=None, tooth='generated'):
    """Per-gear margin at wheel force F_w (N). tooth: 'table' (plain Lewis), 'generated' (x shift factor),
    'as drawn' (x shift factor x CAD outline factor)."""
    b = b or t['b']
    v = W(rpm) * t['r_d']
    out = {}
    for nm, g, f in t['gears']:
        y = Y(g[0]) * (1.0 if tooth == 'table' else SHIFT_Y[g]) * (CAD_Y[g] if tooth == 'as drawn' else 1.0)
        out[nm] = SIG_ALLOW * f / sigma(F_w, b, t['m'], y, v, kv)
    return out, v


def weakest(t, F_w, rpm, kv='cast', b=None, tooth='generated'):
    mg, _ = margins(t, F_w, rpm, kv, b, tooth)
    nm = min(mg, key=mg.get)
    return mg[nm], nm


V5 = train('v5 96-44-40-16 m1, Ø24', 1.0, (96, 0.0), [(44, 0.0), (40, -0.1)], (16, 0.1), 0.012, 5.0,
           [(0.0723, 0.012, 0.004125, RHO['petg'])])                        # Ø24 x 72.3 tread/hub
FACE_W = 15.0                                   # = build_v6.FACE_W (that file needs Fusion to import, so it is repeated)


def v6_train(b):
    return train('v6 42-33-33-14 m1.5, Ø48', 1.5, (42, -0.25), [(33, 0.25), (33, -0.25)], (14, 0.25), 0.024, b,
                 [(0.020, 0.024, 0.004125, RHO['petg']),                     # Ø48 x 20 tread (TPU ~ PETG density, A)
                  (0.0262, 0.007, 0.004125, RHO['petg']), (0.0261, 0.007, 0.004125, RHO['petg'])],   # Ø14 stems
                 shaft_L=0.100 + b / 1e3)                                    # REX shaft grows with the face


V6 = v6_train(FACE_W)
# Load-distribution factor Km: not in calc_v5 or the margins above (Km 1). AGMA (Shigley 14-30) gives 1.19-1.31 for
# b/d 0.7 on stiff mountings, which the printed train is not. Pin-tilt model, 2026-12-07 reviews (assumed wall and case
# stiffness, 0.25-0.4 N/um/mm mesh line stiffness): cantilever pins 2.7-5.3; pins seated in the case at the nominal
# 0.025 radial gap 2.0-2.9; zero-gap (reamed datum) 1.3-1.5; 0.1 gap (loose print) about 3.9. Sensitivity table only.
KM = (1.0, 1.31, 1.5, 2.0, 2.4, 2.7, 3.9)
CAP = 15.0

if __name__ == '__main__':
    for t in (V5, V6):
        print(f"{t['name']}: ratio {t['ratio']:.1f}, driver rp {t['r_d'] * 1e3:.1f}, wheel-gear rp {t['r_g'] * 1e3:.1f}, "
              f"I_w {t['I_w']:.2e}, J_f {t['J_f']:.2e} kg m2; tooth/wheel force: torque {t['frac']['torque']:.2f}, "
              f"relieved {t['frac']['relieved']:.2f}")
    print('\nPitch-line speed (m/s) and margin vs', PITCH_LIM, 'm/s')
    for n in RPMS[1:]:
        print(f"  fly {n:4d}: v5 {W(n) * V5['r_d']:5.1f}   v6 {W(n) * V6['r_d']:5.1f} (margin {PITCH_LIM / (W(n) * V6['r_d']):.2f})")
    print(f"  v6 reaches {PITCH_LIM} m/s at {PITCH_LIM / V6['r_d'] * 30 / math.pi:.0f} rpm (v5 {PITCH_LIM / V5['r_d'] * 30 / math.pi:.0f})")

    for tooth in ('generated', 'as drawn'):
        print(f'\nWeakest-gear bending margin, {tooth} tooth, cast Kv, {CAP:.0f} N cap (rpm 0 = no Barth factor)')
        for basis in ('torque', 'relieved'):
            print(f' [{basis}]')
            for n in RPMS:
                row = []
                for t in (V5, V6):
                    x, nm = weakest(t, CAP * t['frac'][basis], n, tooth=tooth)
                    row.append(f"{t['name'][:2]} {x:.2f} ({nm})")
                print(f"   fly {n:4d}: " + ' | '.join(row))

    print('\nOther cases, generated tooth, weakest gear v5 | v6 at 830 / 1326 / 2000 / 3295 rpm')
    for basis in ('torque', 'relieved'):
        for kv, lab in (('cut', 'N30 mu.5'), ('cast', 'N60 mu.7')):
            Fw = MU_N[lab]
            r = [' / '.join(f"{weakest(t, Fw * t['frac'][basis], n, kv)[0]:.2f}" for n in (830, 1326, 2000, 3295))
                 for t in (V5, V6)]
            print(f"  {basis:8s} Kv {kv:4s} {lab}: {r[0]} | {r[1]}")
    print('  table Y (no shift factor), torque, cast, 15 N: ' + ' | '.join(
        ' / '.join(f"{weakest(t, CAP * t['frac']['torque'], n, tooth='table')[0]:.2f}" for n in (830, 1326, 2000, 3295))
        for t in (V5, V6)))

    print('\nv6 per-gear margins, generated tooth, 15 N cap, cast Kv')
    for basis in ('torque', 'relieved'):
        for n in (0, 1326, 3295):
            mg, v = margins(V6, CAP * V6['frac'][basis], n, 'cast')
            print(f"  {basis:8s} fly {n:4d} (v {v:4.1f}): " + ', '.join(f'{k} {x:.2f}' for k, x in mg.items()))

    print('\nRpm where the weakest gear first drops below a margin (generated tooth, 15 N cap, cast Kv)')
    for basis in ('torque', 'relieved'):
        for target in (1.5, 1.0):
            out = []
            for t in (V5, V6):
                at0 = weakest(t, CAP * t['frac'][basis], 0)[0]
                lo = next((n for n in range(0, 6001, 10) if weakest(t, CAP * t['frac'][basis], n)[0] < target), None)
                out.append(f"{t['name'][:2]} " + (f'below it even at rest ({at0:.2f})' if lo in (0, 10) and at0 < target * 1.01
                                                   else f'{lo} rpm' if lo else 'never below it up to 6000'))
            print(f"  {basis:8s} margin {target}: " + ', '.join(out))

    print('\nLargest squeeze N (mu 0.5) that keeps the weakest gear at margin 1.5 (generated tooth, cast Kv)')
    for basis in ('torque', 'relieved'):
        for n in (830, 1326, 2000, 3295):
            out = [f"{t['name'][:2]} N <= {weakest(t, t['frac'][basis], n)[0] / 1.5 / 0.5:.1f}" for t in (V5, V6)]
            print(f"  {basis:8s} fly {n:4d}: " + ', '.join(out))

    print('\nv6 face-width options (generated tooth, cast Kv, 15 N cap, Km 1): weakest margin at 830 / 1326 / 2000 / 3295 rpm')
    for basis in ('torque', 'relieved'):
        for b in (5.0, 8.0, 10.0, 12.0, 15.0, 18.0):
            t = v6_train(b)                                     # inertias follow the face
            row = [weakest(t, CAP * t['frac'][basis], n)[0] for n in (830, 1326, 2000, 3295)]
            print(f"  {basis:8s} b {b:4.1f} mm: " + ' / '.join(f'{x:.2f}' for x in row) + f"   (frame +{b - 5:.0f} mm vs 5)")
        need = [1.5 / weakest(V6, CAP * V6['frac'][basis], n, b=1.0)[0] for n in (1326, 2000)]
        print(f"  {basis:8s} face for margin 1.5 (b 15 inertias): {need[0]:.1f} mm at 1326, {need[1]:.1f} mm at 2000 rpm")

    print(f'\nKm sensitivity, v6 b {FACE_W:g}, as drawn, cast Kv, 15 N cap: margin at 1326 / 3295 rpm, rpm below 1.5 / 1.0')
    for basis in ('torque', 'relieved'):
        for km in KM:
            f = lambda n: weakest(V6, CAP * V6['frac'][basis] * km, n, tooth='as drawn')[0]
            lo = [next((n for n in range(0, 6001, 10) if f(n) < tg), None) for tg in (1.5, 1.0)]
            print(f"  {basis:8s} Km {km:4.2f}: {f(1326):.2f} / {f(3295):.2f}, below 1.5 at "
                  + ' / '.join('rest' if x == 0 else f'{x} rpm' if x else '>6000' for x in lo))
