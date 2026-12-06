# Shooter v5 design review package (PDR, DRAFT for team validation)

Scope: v5 CAD only (nothing built), reviewed as a **PDR**, with a CDR gap list. v5 replaces v4's two free rollers with a powered Ø24 topspin wheel at the old roller spot. The wheel is geared 6:1 off the flywheel through a 96-44-40-16 m1 train on the hood -x face; the -x frame moved out 8 mm to make room.

Sources of truth:
- `build_v5.py`, and `build_v4.py` / `build_v3.py` / `build_addons.py`, which it runs.
- The saved Fusion document **shooter v5** (Default Project; version 3 when reopened), checked on 2026-12-06. It was reopened the same day for the guard and multi-angle ball-path checks. The hood was zeroed to α 0 for the checks and then put back to its saved pose of α -20.2. Nothing was saved.

Supporting files are in `review/v5/`:
- `calc_v5.py` and `chk_review.py` (first-order calculations) and `calc_v5_output.txt`.
- `fmea.csv` and `fmea_ranked.md`.
- `bom.csv` and `bom_rollup.md`.
- Re-run the tables with `review_tables.py` from the design-review-package skill.

Every number marked "assumed" is a guess to be measured. All prices and lead times are estimates.

## 1. Summary and decision requested

**Decision requested:** approve three things.
- **(a) A test-parts buy and a coupon print.** The buy is one goBILDA set plus 2 MR148ZZ, Ø8 silver steel, a Ø4x14 hardened dowel and a 105 mm REX shaft.
- **(b) Measure before choosing the gear material.** First measure the squeeze force on a real ball at 1.5 mm (a scale and a press are enough). Then run a no-load spin behind a guard, in steps up to **2000 rpm** (the pitch-line limit). **No ball shots through printed gears** until the bending margin at the measured force is at least 1.5.
- **(c) A hold.** Hold the full print set and any order from `V4.md` until a `V5.md` exists.

**PDR result:** conditional pass. Condition: the gear strength is settled (measured squeeze force, then the gear material and size) before the hood is printed, because the pin positions and gear widths are part of the hood. CDR is not ready: no drawings, no v5 test plan, no prototype data.

**The geometry is clean.** Checked in Fusion on 2026-12-06 (section 10):
- Static: 92 bodies. The only overlaps are the 4 chain envelopes on their sprockets, as in v4.
- Upper train mesh: 0.0 mm³ on all 3 meshes. A probe with one gear half a tooth off gives 32.04 mm³, so the check can see the teeth.
- Ring gear: 0.000 mm³ at every degree from -45 to +5.
- Hood sweep from -45 to +5: no overlaps. The closest gap is 0.06 mm, which is the designed guide-pin stop. Next are 0.60 mm to the sonic hub and 0.70 mm to the Rhino wheel and to the 96T driver.
- Ball path: clear of the hood. The upper wheel takes 1.5 mm of the 3.0 mm squeeze, with a peak overlap of 124.4 mm³. Feeding sets the low hood limit: from α -10 down the ball, coming up the column, meets the hood's lower edge before the flywheel grips it (clean at -8). From about -22 the liner arc also runs into the feed wheels (problem 6).

**The open problems are gear strength, speed, fits and paperwork, not geometry:**

| # | Top problem | Evidence | Action |
|---|---|---|---|
| 1 | **The strength of the printed m1 × 5 mm gears is not shown.** The wheel slips, so the gear force is capped at μN = 15 N (assumed). At that load the weakest gear (idlers derated for reversed bending) has margin 2.3 with no dynamic factor. With the metal-gear Barth factors it drops to 0.71-0.96 at 830-1330 rpm and 0.35-0.53 at 2000-3300 rpm. The answer depends on two unmeasured things: the squeeze force and the dynamic load in printed gears | §4; calc_v5 §9 | Measure the squeeze force first. If it is above about 11-14 N (margin 1.5 with the printed-gear Barth factor), use a machined POM or steel 16T and wider or m1.25 idlers |
| 2 | **The operating rpm is unknown.** The wheel turns at 6 × the flywheel. The rpm for 5.2-7.0 m/s lies between about 830-1330 (wheel fully gripping: optimistic, because it slips across the whole band) and about 2460-3300 (one wheel, k 0.42); expect it toward the upper end. At 3300 rpm the upper wheel runs at 20k rpm, the pitch line moves at 16.6 m/s against a 10 m/s assumed limit, and the bearing margin is 1.26 | §4; calc_v5 §1, 2, 3, 8 | Measure exit speed against rpm. Cap in software. Get the 1611 rpm rating |
| 3 | **No guard.** The -x side plate stops at z 45.6, so idler 2 and the 16T (centres at z 53-123 over α -45..+5) and most of idler 1 sit above it, open to fingers. Fusion check: none of the 16T's tip circle and at most 6 of 36 points of idler 2's are behind the plate at any α; idler 1 is mostly covered only at α -45; the 96T's top arc is open. Chains, sprockets and the wheel rim are open. The upper train stores 7.5 J at 3300 rpm (a shot carries 0.49 J) | §10; DFMEA row 4 | Model a -x gear cover and a wheel guard before the first spin |
| 4 | **Fits are drawn at nominal.** The idler pin holes are Ø8.0 for a Ø8.0 pin (build_v5.py:251), so there is no press fit. Two of the three meshes run through hood bearing seats with 0.1 mm slop per side, as large as the whole 0.10 mm centre-distance play. No coupon covers the pin hole, the Ø14 MR148ZZ pocket or the REX bores. A bad mesh means reprinting the 294 cm³ hood | build_v5.py:78, 251, 283 | Gear coupon covering all three mesh paths, at centre distance +0.0 / +0.1 / +0.2 |
| 5 | **The docs and buy list are wrong for v5.** An order from `V4.md` would be 4 bearings short, 2 shafts 8 mm short with no upper shaft, standoffs 8 mm short, the wrong dowel, the wrong spacers, the e-clip grooves in the wrong place, and the whole gear train missing. There is no `V5.md` and `print-v5/` is not exported | §6 mismatch table | Write `V5.md` from the code, then export |
| 6 | **v4 carry-overs are still open.** The wheel-to-hub bolts have only 1.5 mm to the hood and are not in the CAD, which can stop the build. The feed limits the hood angle, as in v4 (-10). Coming up the column, the ball is gripped by the flywheel before it touches the hood only down to about α -8. At -10 the hood's lower edge meets it 15 mm early (85 mm³ overlap by the time the flywheel grips, roughly 0.9 mm); at -15 it is 648 mm³ (roughly 2.4 mm) with no flywheel contact, so the ball jams. Separately, the liner arc runs into the feed Geckos from about -22 (2449 mm³ at -30). So roughly 35 of the 50 deg can't be fed | V4.md:93-99; §10 | Measure the Rhino wheel and bolts first. Keep the shot table at α -8 or above and test -10 on the bench, or rework the liner entry or the feed |
| 7 | **The power sim does not model v5.** It assumes two motors, Ø24 can't be entered, and there is no 6:1 coupling. Added inertia is about +85% (1.7e-4 on 2.0e-4 kg·m²) | power-sim.html:74, 112, 120-135 | Add a one-motor coupled mode |
| 8 | **CAD tooling traps.** `check_all_v5` neither zeroes the hood nor runs `sweep_v5`; run at the saved pose (α -20.2) it reports false overlaps. The hood-to-pinion motion link turns the wrong way (animation only) | build_v5.py:455; build_addons.py:684 | Zero the hood in the check, call the sweep, and flip the link sign |

## 2. Assumptions (stated where used)

- **Ball:** Pollen Ø71.1 mm, 20 g (assumed). Squeeze normal force N 30 N and μ 0.5 (assumed, from the v2 package). Upper case: N 60 N, μ 0.7.
- **Motor 5203-2402-0001:** 5400 rpm free and 0.144 N·m stall (power-sim). The v2 package used 6000 rpm and 0.2 N·m: confirm the data. The drive is 1:1 (14T/14T), so 6000 rpm and 36k at the wheel can't be reached; the bound is 5400 / 32.4k.
- **Exit speed bounds:** 0.42 × rim speed for one wheel (README, upper rpm bound). The ideal pinch is V = 1.25 v_f, or 1.05 v_f at an assumed 0.84 efficiency (lower rpm bound). The upper wheel slips (§4), so the real value lies between the two.
- **Limits:** gear bending allowable 25 MPa, × 0.7 for the idlers (fully reversed bending); gear pitch-line 10 m/s for printed PA12-CF/POM; 1611-0514-4008 bearing 25,000 rpm (no vendor figure found).
- **Gear model:** Lewis with all faces 5 mm (the 16T boss carries no teeth). Gear force = 1.0 × wheel force (dynamic split). Three dynamic cases bracket the answer: none (Kv 1), Barth for cut gears (6.1 + v)/6.1, and Barth for cast/commercial gears (3.05 + v)/3.05, which is the closest match for printed accuracy. Barth was developed for metal gears and is outside its range above about 10 m/s; the low stiffness of plastic gears tends to lower the dynamic load, so the two Barth cases are probably conservative.
- **Materials:** printed parts PETG 1.27 g/cm³; gears PA12-CF 1.10-1.15; steel 7.85.
- **Inertia:** flywheel 2.0e-4 kg·m² (power-sim, two Rhinos and the hub, without the 96T driver).
- **Servo:** 2000-0025-0003 stalls at 0.91 N·m at 6 V. That is 4.18 N·m at the hood through 124/27.
- **Unverified:** the FTC rule text is not in the repo. The 18 in cube is from static-shooter/README.md:23.

## 3. Requirements traceability matrix

Method: A analysis, I inspection (CAD), D demonstration, T test. Status: Pass / Partial / Fail / Gap / Open.

| ID | Requirement (measurable shall) | Original wording | Source | Method | Evidence | Status |
|---|---|---|---|---|---|---|
| R-01 | Hood travel shall give a launch angle of 50-65 deg or more for 1.5-3.0 m shots | "range of angles" | static-shooter README | I | HOOD_LIMITS -45..+5 (build_addons.py:501): exit tangent 13-63 deg (v2 F-18). Unchanged by v5 | Partial |
| R-02 | Ball exit speed shall be 5.2-7.0 m/s, set by flywheel rpm | "launch speed" | README table | A, T | Bounded, not known: about 830-1330 rpm (pinch, lower bound; optimistic because the wheel slips, R-13) to 2460-3300 rpm (one wheel at k 0.42, upper bound). No v5 power model | **Open** (T) |
| R-03 | Ball shall leave with topspin (odd mesh count) | "topspin" | v5 layout | I | 4 gears, 3 meshes, so the wheel turns opposite the flywheel and both contact faces move the same way. mesh_v5 0.0 / 0.0 / 0.0 mm³, probe 32.04 | Pass (CAD) |
| R-04 | Upper rim speed / flywheel rim speed k shall be 1.50 ±0.02 | "faster top wheel" | build_v5.py:81-85 | A | k = (96/16) × 12/48 = 1.500. Tread wear of 0.2 mm on R 12 changes k by 1.7% | Pass |
| R-05 | Upper train shall mesh at every hood angle | "gear works" | build_v5.py:109 | I | Driver is coaxial with the hood, so the driver-idler 1 mesh is the same at every α once idler 1 can turn. The other two meshes ride the hood. Each mesh checked at one tooth phase only | Pass (by symmetry); phase sweep open |
| R-06 | Ring/pinion mesh shall be clean over -45..+5 | "gear works" | build_v4 124T m2 / 27T | I | mesh_v4 worst 0.000 mm³, half-tooth probe 87.52. Motion link sign wrong (animation only) | Pass (parts) |
| R-07 | The -x frame shall move out 8 mm with no clash | "frame change" | build_v5.py:19 | I | 92 bodies, only chain envelopes overlap. Gears at x -86..-81: 0.7 off the hood face, 3.0 off the plate | Pass |
| R-08 | Upper wheel at R 128.1 / 69.5 deg shall keep the 3.0 mm total squeeze | "keep the squeeze" | build_v5.py:81 | A, I | Gap 128.1 - 12 - 48 = 68.1 mm, 3.0 mm squeeze. Ball path at mid-gap (r 82.05) gives 1.5 mm at the wheel, which matches the measured 124.4 mm³ | Pass (geometry) |
| R-09 | Squeeze shall stay 3.0 ±0.5 mm at every α | "consistent squeeze" | v2 R-04 | A, T | Constant by geometry (concentric hood; wheel on a hood shaft). Liner and wheel position need a coupon (PETG shrink 0.35-0.46 mm). TPU growth at speed unknown | Open (T) |
| R-10 | Upper bearings shall run at least 1.5 × under their speed limit | "max rpm" | derived | A | 6 × flywheel against 25k (assumed): margin 4.2 at 985, 1.7 at 2455, 1.26 at 3295. 1.5 needs a flywheel at most 2778 rpm | Pass below 2778; Partial to 4167 |
| R-11 | Gear pitch-line speed shall be at most 10 m/s | "max rpm" | derived (assumed limit) | A | Pitch-line speed = flywheel rim speed on every mesh. 10 m/s = 1989 rpm. Margin 1.50 at 1326, 0.81 at 2455, 0.60 at 3295 | Pass below 1326; **Fail above 2000** |
| R-12 | Gear teeth shall carry the pinch load with bending margin at least 1.5 | "gears strong enough" | derived | A, T | Gear force = 1.0 × wheel force, capped by slip at μN = 15 N (assumed). Weakest gear (idlers × 0.7): 2.3 with no dynamic factor. Printed-gear Barth: 0.96 at 830 rpm, 0.71 at 1326, 0.53 at 2000, 0.35 at 3295. Cut-gear Barth: 1.35 / 1.08 / 0.86 / 0.61. Upper case (42 N): 0.81 static, at most 0.52 with Barth. Margin 1.5 at 1326 rpm with the printed-gear factor needs N ≤ 14 N | **Not shown** (depends on the measured N and the dynamic factor) |
| R-13 | Upper wheel shall add speed without slipping (Ft at most 0.67 μN) | "grip" | derived | A | Needs 18.7 N at 5.2 m/s and 33.9 N at 7.0 m/s (including reversing the ball's rolling backspin) against μN 15 N: margin 0.80 / 0.44. The wheel slips across the whole band. Cost: less benefit than planned, tread heat and wear | Fail against the criterion (not a stopper) |
| R-14 | Hood shall hold within 1 deg under gravity and shot reaction | "hood stays put" | v2 R-06 | A, T | Gravity 0.24 N·m against 4.18 (margin 17). Shot reaction 0.96-3.0 N·m signed (margin 4.4-1.4); upper case up to 8.0 (0.52). The load is a 2-3 ms pulse, so deflection is the real test | Open (T) |
| R-15 | Upper hub shall hold centrifugal stress with margin at least 2 | "no burst" | derived | A | 1.25 MPa at 27k, 1.8 at 32.4k (bound) against 20 MPa PETG (assumed): margin 16 / 11 | Pass |
| R-16 | Upper-wheel unbalance load shall stay under 50% of the bearing design load | "vibration" | derived | A | e 0.1 mm (assumed): 27.6 N at 25.9k, 43 N at 32.4k against 60 N (assumed) | Pass to 4320 rpm |
| R-17 | Spin-up to set speed in at most 2.5 s | "ready to shoot" | derived (assumed) | A | Upper train +63% inertia, driver +22%. About 1.4 s to 3295 rpm, 2.6 s to 4500 | Pass to 3295 |
| R-18 | Wheel, gears and chains shall be enclosed before spin-up | "safe" | bench-test.md; FTC (confirm) | I | No guard in the CAD. The -x plate top is z 45.6 (measured plate z span 140.6 from z -95; matches the code), and idler 2 and the 16T are above it at every α. Confirmed in Fusion (plate z -95.0..45.6; 0 of 36 tip points of the 16T and at most 6 of 36 of idler 2 behind the plate, α -45..+5). Stored energy 1.3 J at 1400, 7.5 J at 3295 | **Gap** |
| R-19 | No clash through -45..+5, clearance at least 0.5 mm (stops excepted) | "fits" | derived | I | sweep_v5: none. 0.06 at the designed stop; then 0.60, 0.70, 0.70 | Pass |
| R-20 | Envelope at most 457 mm per axis | "fits robot" | static-shooter README:23 | I | x 199, y 241.9, z 227 mm at α 0. Mount ICD missing | Pass; ICD Gap |
| R-21 | Every printed part fits a 256 × 256 bed | "printable" | v2 R-12 | I | Largest: side plates 241.9 × 140.6, hood 164.5 × 146.0 × 97.8 (294.2 cm³, needs support). STLs not exported | Pass (fit); Open (support, export) |
| R-22 | Buy and print lists shall match the v5 CAD | "docs correct" | v2 R-17 | I | No V5.md; 13 mismatches with V4.md (§6) | **Fail** |
| R-23 | Gear plane axial stack shall keep the gears off the hood and the plate | "no play" | build_v5.py:19-20, 136-137 | I, T | 0.7 to the hood face, 3.0 to the plate, pin end 1.0 to the plate. Printed tolerances not stacked | Open |
| R-24 | Ball path shall clear fixed parts at every hood angle the shot table uses | "ball gets through" | V4.md:98 | I | Hood parts: ball_v5 (α-invariant, hood frame) clear. v5 in Fusion: column-to-hood handoff clean at α 0, -5 and -8 (the flywheel grips first); from -10 the hood's lower edge meets the ball before the flywheel (85 mm³ at -10, 648 at -15, 1655 at -20). Liner arc against fixed parts: clear at α +5..-20; feed Geckos from -22. Feed column clear except the Geckos' designed grip (z -80..-48) | **Open** (pass at α -8 and above; -10 marginal; needs the shot table's α range) |
| R-25 | A v5 verification plan with pass criteria shall exist | "tested" | v2 R-21 | D | bench-test.md is for the turret rig | **Gap** |
| R-26 | Motor at or below 80% of free speed | "no overload" | v2 R-18 | A | 80% = 4320 rpm; the gear and bearing caps govern first | Pass |

Carried from v2 and not re-evaluated: the Nectar gate (Gap), wheel change time, chain tension, speed drop per ball, and the mass budget (v5 adds about 0.2 kg, assumed).

## 4. Analysis evidence (first order; `py -I calc_v5.py`, `py -I chk_review.py` in `review/v5/`)

| Check | Result | Margin |
|---|---|---|
| Speeds (flywheel / upper rpm; rims in m/s) | 1000 / 6000 (5.0, 7.5); 2455 / 14,730 (12.3, 18.5); 3300 / 19,800 (16.6, 24.9); 4500 / 27,000 (22.6, 33.9); 5400 / 32,400 is the free-speed bound | n/a |
| Rpm for 5.2-7.0 m/s | 830-1330 if the wheel grips (ideal 1.25 v_f to 1.05 v_f) up to 2460-3300 for one wheel at k 0.42. **Measure** | n/a |
| Upper bearings, 1611 | 6 × flywheel against 25k (assumed) | 4.2 at 985, 1.7 at 2455, 1.26 at 3295, 0.93 at 4500 |
| Idler bearings, MR148ZZ | 2.18× and 2.4× flywheel: 10,800 rpm at 4500 | 2.3 at 4500 |
| Squeeze at the upper wheel | 1.5 mm of the 3.0 mm; contact chord 10.4 mm; matches 124.4 mm³ | n/a |
| Wheel force needed (including reversing the ball's backspin) | 18.7 N (5.2 m/s), 33.9 N (7.0 m/s) against μN 15 N; the wheel slips over the whole band | 0.80 / 0.44 |
| Gear force | Dynamic split gives 1.0 × wheel force (a static balance gives 1.5×); capped at 15 N (nominal) or 42 N (upper case) | n/a |
| Lewis at the 15 N cap, no dynamic factor (Kv 1); 16T / 44T / 40T / 96T, idlers × 0.7 | 10.2 / 7.6 / 7.7 / 6.8 MPa at any rpm | 2.46 / 2.32 / 2.27 / 3.70 |
| Same, printed-gear Barth (3.05 + v)/3.05; 16T / 44T / 40T / 96T, idlers × 0.7 | 830 rpm: 1.04 / 0.98 / 0.96 / 1.56. 1326: 0.77 / 0.73 / 0.71 / 1.16. 2000: 0.57 / 0.54 / 0.53 / 0.86. 3295: 0.38 / 0.36 / 0.35 / 0.58 | weakest below 1.0 above about 780 rpm |
| Same, cut-gear Barth (6.1 + v)/6.1 (optimistic) | 830: 1.46 / 1.38 / 1.35 / 2.20. 1326: 1.17 / 1.11 / 1.08 / 1.77. 2000: 0.93 / 0.87 / 0.86 / 1.40. 3295: 0.66 / 0.62 / 0.61 / 1.00 | weakest below 1.0 above about 1550 rpm |
| Squeeze force for margin 1.5 (printed Barth) | Gear force ≤ 7.1 N at 1326 rpm, ≤ 5.3 N at 2000, so N ≤ 14 N / 11 N at μ 0.5 | measure N |
| Pitch-line speed | = flywheel rim speed: 6.7 m/s at 1326, 12.3 at 2455, 16.6 at 3295 against 10 (assumed) | 1.5 / 0.81 / 0.60 |
| Spin-up tooth load | About 1.2 N at stall | above 8 |
| Added inertia | Upper wheel and shaft 2.98e-6 × 36 = 1.08e-4; idlers 1.7e-5; driver about 4.4e-5; total about 1.7e-4 = +85% on 2.0e-4 | n/a |
| Stored energy, upper train | 1.3 J at 1400, 7.5 J at 3295, 13.9 J at 4500 (shot 0.49 J) | n/a |
| Spin-up (torque taper) | About 1.4 s to 3295; 2.6 s to 4500 with the driver | 2.5 s target |
| Hood gravity | 274 g moving (hood at 40% solid, assumed), max 0.243 N·m against 4.18 | 17 |
| Hood shot reaction | Liner 1.74, wheel 1.74, driver 0.72 N·m; signed 0.96-3.0 (upper case 2.3-8.0) | 4.4-1.4 (1.9-0.52) |
| Servo pinion / ring at stall (33.7 N) | 12.1 / 3.1 MPa | 2.07 / 8.0 |
| Hub centrifugal (annulus) | 1.25 MPa at 27k | 16 |
| Unbalance (e 0.1 mm) | 27.6 N at 25.9k against 60 N | 2.2 |
| Upper shaft critical speed (simply supported, 85 mm, assumed) | About 79-90k rpm | 2.4 at 32.4k |
| Magnus (CL 0.1-0.2, assumed) | Ball spin about 450 rpm at 7 m/s gives 0.16-0.33 m of extra drop at 3 m. The ballistics table has no Magnus term, and its k 0.42 rows do not apply to v5 | n/a |

Not computed: Hertz wear, gear separation loads on the hood bearings, ball compliance (N is assumed), idler pin pull-out from PETG, TPU tread growth (about 1.4 MPa hoop at 27k if it is a loose sleeve, roughly 5% growth).

## 5. DFMEA (ranked; AIAG-VDA 1-10; RPN = S × O × D; `review_tables.py fmea`, threshold 100)

22 failure modes: 9 High action priority, 17 at or above RPN 100. Detection is 3-8 because nothing is built. Proposed owner: mech lead, unless marked P (programmer). Proposed due date: before print release, unless stated otherwise. Rpm figures are bounds (§2); the operating rpm is unknown.

| # | Item | Failure mode | S | O | D | RPN | AP | Action |
|---|---|---|---|---|---|---|---|---|
| 1 | Printed m1 gear teeth (16T, 44T, 40T; 5 mm) | Bending fatigue or fracture under the pinch load | 8 | 6 | 8 | 384 | H | At the 15 N cap: margin 2.3 static, 0.71-0.96 at 830-1326 rpm with the printed-gear Barth factor (§4). Measure the squeeze force; if above about 11-14 N, use a machined POM/steel 16T and wider or m1.25 idlers. No ball shots through printed gears until margin ≥ 1.5 |
| 2 | Upper wheel and shaft imbalance | Vibration shakes the hood, loosens snap seats | 7 | 7 | 8 | 392 | H | Static-balance the hub (e 0.2 mm on the 37.5 g hub gives 47 N at 24k). Stepped spin test with a vibration check |
| 3 | Printed m1 gears 96/44/40/16 | Wear or fusing at high pitch-line speed | 8 | 6 | 8 | 384 | H | Pitch line 16.6 m/s at 3300 rpm against 10 (assumed). Confirm PA12-CF on the Bambu, or machine/POM the 16T. Guarded no-load run at 1500 / 2000 rpm (mech lead + P) |
| 4 | Gear train open on the -x side | Pinch or debris hazard | 9 | 5 | 6 | 270 | H | -x plate top z 45.6; idler 2 and the 16T are above it at every α (confirmed in Fusion). Printed cover and a label before the first spin |
| 5 | Feed wheel vs hood angle (v4) | No feed below about α -10 | 7 | 6 | 6 | 252 | H | v5 Fusion check: from α -10 the ball meets the hood's lower edge before the flywheel grips it (clean at -8); the Geckos also block the liner arc from -22. About 35 of 50 deg have no feed. Check which α the shot table needs; limit in code or redesign the feed (P) |
| 6 | Upper bearings, 4 × 1611 | Overheating or seat creep | 7 | 5 | 7 | 245 | H | dmN 0.26e6 at 24k. Get the vendor limit; no-load spin test at the cap |
| 7 | Upper-shaft e-clips (they spin) | Clip lost at speed; shaft walks | 7 | 5 | 6 | 210 | H | About 3800 g at r 5.9 mm at 24k. Spin test; shaft collar if a clip walks |
| 8 | Wheel-to-hub bolts (v4) | Stack doesn't fit (1.5 mm each side; bolts not in the CAD) | 8 | 5 | 5 | 200 | H | Measure the real Rhino wheel, hub and bolts **now** |
| 9 | Idler pins in the hood wall | Pin loose or tilting | 7 | 5 | 5 | 175 | H | Hole Ø8.0 for a Ø8.0 pin = no interference. Pin-hole coupon; retaining compound if loose |
| 10 | power-sim.html | Wrong spin-up and rpm (two motors, no coupling) | 5 | 7 | 5 | 175 | M | Add a one-motor coupled mode, +85% inertia (1.7e-4 kg·m²) (P) |
| 11 | Coupons | No coupon for the pin hole, the Ø14 pocket or the REX bore | 6 | 6 | 4 | 144 | M | Add one coupon for the three new fits |
| 12 | Motor rear sleeve (1.5 mm printed wall) | Softens from motor heat | 6 | 4 | 6 | 144 | M | Measure the case temperature after a 5 min run (first assembly) |
| 13 | 96T driver on REX flats | Bore rounds off | 7 | 3 | 6 | 126 | M | REX-bore coupon |
| 14 | 0.70 mm axial gap, hood face to driver / Rhino | Hood rubs the driver | 6 | 4 | 5 | 120 | M | The gap is axial and constant. Measure end float at assembly |
| 15 | Stale V4 numbers after the 8 mm shift | Wrong tie rods, shafts or e-clip grooves | 5 | 6 | 4 | 120 | M | Standoffs 107.5, shafts 160 / 158.5 / 105; write V5.md before ordering |
| 16 | Upper hub and TPU tread | Hub bursts or tread delaminates | 9 | 2 | 6 | 108 | M | Stress about 1 MPa, so burst is unlikely. The tread isn't modelled: define it; spin test behind the guard |
| 17 | MR148ZZ idlers | Seize or drag | 6 | 3 | 6 | 108 | M | Ø14.0 pocket on a Ø14.0 OD needs the coupon; spares |
| 18 | Motion link (CAD) | Pinion turns the wrong way; false overlaps | 4 | 8 | 3 | 96 | L | Flip the link sign; zero the hood in check_all_v5 (P) |
| 19 | Idler 1 pin end to the -x plate | Pin touches the plate | 5 | 3 | 5 | 75 | L | Axial 1.00 mm. Feeler gauge at assembly |
| 20 | Hood-to-wheel coupling | Wheel speed shifts while the hood moves | 3 | 8 | 3 | 72 | L | By design: about 82 wheel rpm at 82 deg/s. Don't shoot while the hood moves |
| 21 | Guide pin Ø4x14 | Damaged at stall | 6 | 3 | 4 | 72 | L | 38 N at r 110; software limits |
| 22 | Hood servo hold (gravity) | Can't hold | 7 | 2 | 5 | 70 | L | Weight moment at most 0.24 N·m against 4.18 (margin 17) |

Every mode with S of 8 or more (rows 1, 3, 4, 8, 16) traces to a design control or an action. Today the controls are CAD checks only. Rows 2, 3, 6, 7 and 16 share one test: a guarded, stepped spin rig. Row 1 needs a squeeze-force measurement first.

## 6. Multi-level BOM (est.), unit cost **$297.56** (qty 1; $296.57 without coupons)

`review_tables.py bom`: 68 rows. **Longest lead: V5-801, M5 hex standoff 107.5 mm × 2, 3 wk (est.)**; 2 wk if cut in house. Filament: PETG at $20/kg; gears in PA12-CF at $80/kg (assumed). The hub/tread split of the one Ø24 body is assumed.

**Pareto (16 lines = 80%):**

| # | Part | $ | % |
|---|---|---|---|
| 1 | Servo 2000-0025-0003 | 45.00 | 15.1 |
| 2 | Motor 5203-2402-0001 | 36.00 | 12.1 |
| 3 | Rhino 96 mm × 2 | 26.00 | 8.7 |
| 4 | Gecko × 2 | 15.00 | 5.0 |
| 5 | Servo block kit 3217-0001-2501 | 14.00 | 4.7 |
| 6 | Channel 1121-0009-0240 | 13.00 | 4.4 |
| 7 | 14T sprockets on the flywheel shaft × 2 | 12.00 | 4.0 |
| 8 | Channel 1121-0007-0192 | 11.00 | 3.7 |
| 9 | Sonic hub 1309-0016-4008 | 10.00 | 3.4 |
| 10-11 | 1611 bearings: hood × 4 and upper × 4 | 10.00 each | 3.4 each |
| 12 | Hood print | 8.59 | 2.9 |
| 13-14 | REX shafts 160 and 158.5 | 8.50 each | 2.9 each |
| 15-16 | Chain pack (1 m) and M5 standoffs × 2 | 8.00 each | 2.7 each |

The servo and motor alone are 27.2%. The new upper train (V5-500) adds $29.95 (10%).

| L | Part no. | Description | Qty | Unit $ | Ext $ | Make/buy | Lead wk |
|---|---|---|---|---|---|---|---|
| 2 | V5-100 | Frame and plates | 1 | | | | |
| 3 | 1121-0009-0240 | U-channel 240 | 1 | 13.00 | 13.00 | buy | 2 |
| 3 | 1121-0007-0192 | U-channel 192 | 1 | 11.00 | 11.00 | buy | 2 |
| 3 | V5-101/102/103 | Side plate -x, +x, feed backstop (print) | 1 each | | 6.15 | make | 0.5 |
| 2 | V5-200 | Flywheel | 1 | | | | |
| 3 | V5-201 | REX shaft 160 mm | 1 | 8.50 | 8.50 | buy | 2 |
| 3 | 1309-0016-4008 | Sonic hub | 1 | 10.00 | 10.00 | buy | 2 |
| 3 | 3614-0014-0096 | Rhino 96 mm (part number from the CAD name; confirm) | 2 | 13.00 | 26.00 | buy | 2 |
| 3 | 3302-4008-0014 | 14T sprocket, flywheel shaft (drive + feed) | 2 | 6.00 | 12.00 | buy | 2 |
| 3 | 1611-0514-4008 | Bearing, flywheel | 2 | 2.50 | 5.00 | buy | 2 |
| 3 | V5-206..211 | Wheel sleeve; spacers 7.2, 5.6, 5.5, 1.5, 4.5 (print) | 6 | | 0.21 | make | 0.5 |
| 3 | 2106 | REX e-clip | 2 | 0.40 | 0.80 | buy | 2 |
| 2 | V5-300 | Feed wheel | 1 | | | | |
| 3 | V5-301 | REX shaft 158.5 mm | 1 | 8.50 | 8.50 | buy | 2 |
| 3 | 3613-4008-0032 | Gecko | 2 | 7.50 | 15.00 | buy | 2 |
| 3 | 3302-4008-0014 | 14T sprocket, feed shaft | 1 | 6.00 | 6.00 | buy | 2 |
| 3 | 1611-0514-4008 | Bearing, feed | 2 | 2.50 | 5.00 | buy | 2 |
| 3 | V5-305..307 | Spacers 26.1, 42, 35.5 (print) | 3 | | 0.03 | make | 0.5 |
| 3 | 2106 | REX e-clip | 2 | 0.40 | 0.80 | buy | 2 |
| 2 | V5-400 | Hood | 1 | | | | |
| 3 | V5-401 | Hood print (+15% support, assumed) | 1 | 8.59 | 8.59 | make | 0.5 |
| 3 | 1611-0514-4008 | Bearing, hood | 4 | 2.50 | 10.00 | buy | 2 |
| 2 | V5-500 | Upper wheel and gear train (new) | 1 | | 29.95 | | |
| 3 | V5-501 | REX shaft 105 mm | 1 | 6.50 | 6.50 | buy | 2 |
| 3 | V5-502/503 | Hub (PETG) and tread (TPU), split assumed | 1 each | | 0.86 | make | 0.5-1 |
| 3 | 1611-0514-4008 | Bearing, upper shaft | 4 | 2.50 | 10.00 | buy | 2 |
| 3 | 2106 | REX e-clip | 2 | 0.40 | 0.80 | buy | 2 |
| 3 | V5-506..509 | Gears 96T, 44T, 40T, 16T m1 (PA12-CF assumed) | 1 each | | 4.49 | make | 2 |
| 3 | MR148ZZ | Bearing 8x14x4 | 2 | 1.00 | 2.00 | buy | 2 |
| 3 | V5-511 | Pin Ø8 × 15.5 silver steel, groove turned | 2 | 1.50 | 3.00 | make | 1 |
| 3 | V5-512/513 | Shims Ø10 × 0.7 and × 1.1 (not stock sizes) | 2 each | 0.50 | 2.00 | make | 1 |
| 3 | (size unverified) | E-clip for the Ø8 pin groove | 2 | 0.15 | 0.30 | buy | 1 |
| 2 | V5-600 | Drive | 1 | | | | |
| 3 | 5203-2402-0001 | Motor | 1 | 36.00 | 36.00 | buy | 2 |
| 3 | 3302-4008-0014 | 14T sprocket, motor | 1 | 6.00 | 6.00 | buy | 2 |
| 3 | V5-601/602 | Motor rear sleeve, spacer 9.1 (print) | 1 each | | 0.14 | make | 0.5 |
| 3 | 3308-0008-1000 | 8 mm chain, 1 m; cut 56 + 32 links (704 mm) | 1 | 8.00 | 8.00 | buy | 2 |
| 2 | V5-700 | Servo | 1 | | | | |
| 3 | 2000-0025-0003 | Servo | 1 | 45.00 | 45.00 | buy | 2 |
| 3 | 3217-0001-2501 | Servo block kit | 1 | 14.00 | 14.00 | buy | 2 |
| 3 | V5-703 | Pinion 27T m2 (print) | 1 | 0.22 | 0.22 | make | 0.5 |
| 2 | V5-800 | Tie rods and fasteners | 1 | | | | |
| 3 | V5-801 | M5 hex standoff 107.5 mm | 2 | 4.00 | 8.00 | buy | **3** |
| 3 | V5-802 | Hardened dowel Ø4 × 14 | 1 | 0.60 | 0.60 | buy | 1 |
| 3 | V5-803..806 | M5x12 ×2, M5x10 ×2, M5 washer ×2, M4x8 ×15 | | | 2.08 | buy | 1 |
| 2 | V5-900 | Test coupons (one-off) | 1 | | 0.99 | make | 0.5 |

Not in the BOM: chain connecting links and a tool; the Rhino wheel-to-hub screws (not in the CAD); retaining compound and threadlocker; a hardened nozzle and dry box for PA12-CF (or machined POM); silver-steel stock and lathe time; spare e-clips, gears and bearings.

**Mismatches between `V4.md` and the v5 CAD (an order from V4.md would be short or wrong):**

| # | V4.md says | v5 CAD | Effect |
|---|---|---|---|
| 1 | 8 × 1611 (V4.md:60) | 12 (2 flywheel, 2 feed, 4 hood, 4 upper) | 4 short |
| 2 | 4 REX e-clips | 6 REX (2106) plus 2 pin clips | Short; pin clip size unverified |
| 3 | Flywheel shaft 152, feed 150.5 | 160, 158.5, plus a new 105 mm upper shaft | 2 shafts 8 mm short; no upper shaft |
| 4 | M5 standoffs 99.5 | 107.5 (18.5 - (-89)) | Both 8 mm short |
| 5 | Ø3 × 6 dowel | Ø4 × 14 hardened, in a 4.9 mm groove | Wrong part |
| 6 | Rollers 2 × Ø13 and Ø6 rods | Removed (and the roller-bore coupon) | Don't cut or print |
| 7 | M4x8 × 17 | 15 | 2 spare |
| 8 | Spacers include 4 and 34 | 5.5 and 42 instead | 2 wrong spacers |
| 9 | Not listed | 4 m1 gears, motor rear sleeve, 2 pins, 2 MR148ZZ, 4 shims, 2 pin clips | Missing |
| 10 | Not listed | TPU tread: one body in the CAD, one STL (`upper-wheel-hub.stl`) | Split the hub and tread before printing |
| 11 | print-v4 list | The hood, both plates and the backstop all change (+8 mm in x); the gears, hub and sleeve are new | print-v4 STLs of these parts are obsolete; export print-v5 |
| 12 | E-clip grooves: flywheel +x 150.0-150.7, feed +x 148.5-149.2 | 158.0-158.7 and 156.5-157.2 (-x grooves 1.4-2.1 unchanged); upper shaft 0.8-1.6 and 103.4-104.2 (clip drawn 0.8 thick against 0.7 for REX clips: check) | Grooves cut in the wrong place |
| 13 | Part numbers incomplete | CAD names: Rhino 3614-0014-0096, sprocket 3302-4008-0014, chain 3308-0008-1000, e-clip 2106 | Confirm on the goBILDA site |
| 14 | 4 sprockets | 4 (2 flywheel, 1 feed, 1 motor) | OK |

## 7. Risk register (likelihood × consequence, 5 × 5; all ratings are judgements)

| ID | Risk | L | C | Score | Mitigation | Owner | Escalation trigger |
|---|---|---|---|---|---|---|---|
| K-0 | Printed m1 gear teeth may be too weak for the pinch load: at the 15 N cap, margin 2.3 static but 0.71-0.96 at 830-1326 rpm with the printed-gear Barth factor | 3 | 4 | 12 | Measure the squeeze force; machined POM/steel 16T, wider or m1.25 idlers; no ball shots through printed gears until margin ≥ 1.5 | Mech lead | Measured N above 14 N, or any tooth damage |
| K-1 | Printed m1 mesh binds or is noisy: nominal pin holes, 0.1 mm seat slop on 2 of the 3 meshes, gear material not yet sourced. A bad mesh means reprinting the 294 cm³ hood | 4 | 4 | 16 | Gear coupon covering all three paths at centre distance +0.0 / +0.1 / +0.2; specify the pin fit; fix pin positions before the hood print | Mech lead | Coupon binds at +0.10, or backlash above 0.3 mm |
| K-2 | The operating rpm turns out above 2000 (likely, since the wheel slips): pitch line beyond 10 m/s; above 2778 the bearing margin drops below 1.5 | 3 | 5 | 15 | No-load spin capped at 2000 rpm; measure exit speed against rpm; consider a lower ratio (changes k) | Mech lead + programmer | 7 m/s needs more than 2000 rpm |
| K-3 | Guard: the -x plate ends at z 45.6, below idler 2 and the 16T; chains, sprockets and the wheel rim are open; 7.5 J at 3300 rpm | 3 | 5 | 15 | -x gear cover and a wheel guard in the CAD; no spin without them | Mech lead | Before the first spin |
| K-4 | Wheel-to-hub bolts don't clear the hood (1.5 mm, bolts not in the CAD) | 3 | 5 | 15 | Measure the real parts before printing | Mech lead | The stack doesn't fit |
| K-5 | Ordering from the stale V4.md (§6, 13 mismatches) | 4 | 3 | 12 | Write V5.md from the code; export print-v5 | Mech lead | Any order placed before V5.md exists |
| K-6 | Upper wheel imbalance, TPU tread retention, spinning e-clips at 15-20k rpm | 3 | 4 | 12 | Balance the hub; define the tread; stepped spin test | Mech lead | Wobble, heat or a clip walking |
| K-7 | Print schedule and process: 635 cm³ solid plus coupons; PA12-CF needs a hardened nozzle and drying; 2-3 reprints likely | 4 | 3 | 12 | Coupons first; slicer hours; POM or machined fallback | Mech lead | Coupon gate slips a week |
| K-8 | Power sim and ballistics don't fit v5 (two motors, no coupling, +85% inertia, no Magnus term, k 0.42 table) | 5 | 2 | 10 | One-motor coupled sim; measure; add Magnus | Programmer | Bench differs from the sim by over 15% |
| K-9 | Feed at low hood angles: from α -10 down the ball meets the hood's lower edge before the flywheel grips it (clean at -8); the Geckos also block the liner arc from -22 | 3 | 3 | 9 | Check the shot table's α range; limit in code, rework the liner entry, or move the feed | Programmer | The shot table needs α below -8 |
| K-10 | Hood hold under the shot pulse (signed 1-3 N·m, upper case 8 N·m against 4.18) | 2 | 3 | 6 | Measure hood deflection on the first shots | Mech lead | Deflection over 1 deg |

## 8. PDR / CDR checklist

| Gate | Item | Result | Evidence |
|---|---|---|---|
| PDR | Architecture and interfaces (ICD) | **Gap** | Internal interfaces are defined: gear plane x -86..-81, plate inner face -89, the 8 mm shift. Robot mount, transfer feed, wiring and guard are not |
| PDR | First-order analyses | **Pass (draft)** | §4. Gear bending is not shown adequate (R-12: 2.3 static, below 1 with Barth); key inputs still open: squeeze force and operating rpm |
| PDR | Make/buy and long-lead items | **Pass** | §6: standoffs 3 wk (est.); PA12-CF filament 2 wk (assumed); shims and pins are made |
| PDR | DFMEA started; High-AP rows have actions | **Pass** | 22 modes, 9 High, each with an action; owners and dates proposed |
| PDR | Preliminary BOM and cost | **Pass (est.)** | $297.56; no cost target exists |
| PDR | Test and verification plan | **Fail** | None for v5 (bench-test.md is for the turret rig) |
| CDR | Drawings, GD&T | **Fail** | None. Needed: pin bores and press depth 7.8, bearing seats Ø14.2, liner R116.1, the three centre distances |
| CDR | Analyses final with margins | **Fail** | Gear, bearing and pitch-line margins depend on the unmeasured rpm |
| CDR | DFMEA actions closed | **Fail** | 0 of 9 High closed |
| CDR | DFM with the chosen process | **Fail** | Gear material and process not chosen; hood support undecided |
| CDR | BOM with quotes | **Fail** | Estimates only |
| CDR | Prototype test correlated | **Fail** | Nothing built |
| CDR | Production and inspection plan | **Fail** | No v5 assembly order (V4.md omits the gear train, pins and upper shaft) |

**CDR gap list:**
1. Measured squeeze force and a gear material and size with bending margin ≥ 1.5; gear coupon results and a locked pin fit.
2. A spin-test log up to the chosen cap, with the 1611 rating.
3. Measured exit speed against rpm.
4. A coupled power sim.
5. V5.md with the print list, buy list, e-clip grooves and assembly order.
6. A guard design.
7. Hood hold measured under a shot.
8. Robot mount and transfer ICD.
9. print-v5 exported, with slicer hours.
10. Drawings.
11. A tooth-phase sweep in the checks.

## 9. Action items (proposed owner: mech lead unless marked; due before the coupon gate unless marked)

1. **Measure the Rhino wheel, hub and bolts** against the 1.5 mm hood gap (V4.md item 1). This can stop the build, so do it first.
2. **Measure the squeeze force** of a real ball pressed 1.5 mm between Ø24 and Ø96 rollers (or flat plates, as an upper bound). It sets the gear load (μN) and decides the gear material and size (§4: margin 1.5 needs N ≤ 11-14 N with printed m1 × 5 mm gears).
3. **Write `V5.md` from `build_v5.py`:** buy list (12 × 1611, 6 + 2 e-clips, shafts 160 / 158.5 / 105, standoffs 107.5, Ø4 × 14 dowel, spacers 5.5 and 42, pins, shims, MR148ZZ, gears), e-clip groove table, print list, assembly order (including the gear train and the upper shaft). Then run `export_v5`.
4. **Gear coupon:** pins in a PETG wall, one pair on a Ø14.2 seat plus REX, MR148ZZ pocket, centre distance +0.0 / +0.1 / +0.2. Decide the pin fit (undersize hole, ream or retaining compound).
5. **Guard:** model a -x gear cover and a wheel/chain guard (everything above z 45.6 on the -x side).
6. **Gear material and size:** from the measured squeeze force. Options: machined POM or steel 16T (steel would make the 44T/40T idlers the weakest), wider gears (the gear plane has 0.7 + 3.0 mm of spare room; DELTA could grow), or m1.25. Confirm PA12-CF on the Bambu (hardened nozzle, dry box) if the gears stay printed.
7. **Ask goBILDA for the 1611-0514-4008 speed rating.**
8. **First spin plan (programmer + mech lead):** no-load first, software cap at 2000 rpm, steps of 500 rpm, guard on; check heat, noise and wobble. Ball shots only once the gear margin at the measured squeeze force is at least 1.5; then measure exit speed against rpm.
9. **CAD fixes (programmer):** `check_all_v5` should zero the hood joint and call `sweep_v5` and `ball_feed_v4`; flip the hood-to-pinion link sign (build_addons.py:684, reversed True → False; check in Fusion); add a tooth-phase sweep per mesh. Model the TPU tread.
10. **Power sim:** one-motor coupled mode with +1.7e-4 kg·m², and a Magnus term in the ballistics (programmer).
11. **Update docs:** the Mechanical/README.md shooter row (still says v2), issues.md (v5 entries), the shooter-v2 README and PRINT-LIST (still v3).

## 10. CAD check log (Fusion, 2026-12-06, doc `shooter v5`)

- **Parked pose trap.** The document was saved with the hood joint at +20.2 (α -20.2) and the pinion at -92.77. Run at that pose, `check_all_v5` reported false overlaps: driver × idler 1 27.9 mm³, pinion × hood 5.8 mm³, ring mesh up to 372 mm³, and wheel squeeze 0. All the results below were taken with the hood zeroed, which reproduces the build session's numbers exactly. The joint was then restored.
- **check_static_v4:** 92 bodies; the 4 chain envelopes on their sprockets at 1217.43 mm³ each (expected).
- **mesh_v5:** 0.0 / 0.0 / 0.0 mm³; probe 32.04 mm³.
- **mesh_v4:** worst 0.000 mm³ from -45 to +5 in 1 deg steps; probe at least 87.52 mm³.
- **ball_v5:** clear; wheel squeeze 4.0 / 78.3 / 124.4 / 78.3 mm³ at hood t 63.5 / 66.5 / 69.5 / 72.5 deg.
- **sweep_v5 (-45..+5, step 5):** no overlaps.
  - Under 3 mm: guide pin 0.06 (stop); sonic hub 0.60; Rhino A 0.70; 96T driver 0.70; wheel sleeve 0.99 at -25.
  - Idler 1 pin to the -x plate 1.00; hood to the +x plate 1.00; bearings to the hub / Rhino 1.50.
  - Spacers 2.15 at +5; idler 1 e-clip to the plate 2.20; feed backstop 2.58 at -30; idler 1 shim to the plate 2.90; bearing D to the +x plate 3.00.
- **Motion link:** at hood α -20.2 the link puts the pinion at -92.77 deg (5.65 mm³ into the hood). Rotating the pinion by +185.54 deg gives 0.0, so the link sign is reversed. The parts themselves are fine.
- **Guard coverage (-x plate against the gear tip circles), rerun in Fusion after reopening:** the plate spans x -95.3..-89.0, z -95.0..45.6. Points on each tip circle (36 per gear) were tested for being behind the plate, seen from -x:
  - 16T (tip r 9.1): 0/36 at every α from -45 to +5.
  - Idler 2 (tip r 20.9): 6/36 at α -45, 0/36 from -30 up.
  - Idler 1 (tip r 23.0): 24/36 at -45, 16 at -30, 12 at -20, 6 at -10, 0 at 0 and +5.
  - 96T driver (tip r 49.0): 26/36; the top arc (60-120°, z 42-49) and a strip at 150-170° are open.
  - Gear centres as derived: idler 1 z 66.6, idler 2 z 108.6, 16T z 120.0 at α 0; z 31.7, 63.3, 53.1 at α -45; the 16T reaches z 123.4 at α +5.
- **Ball path against fixed parts, rerun in Fusion with the hood zeroed:** a Ø71.1 ball on r 82.05 from hood θ -2 (LINER_TH[0]) to 73.5 (UW_TH + 4), then 150 mm of straight flight, rotated to each α. The hood and flywheel are left out (ball_v5 covers them).
  - Clear at α +5, 0, -10, -15, -20.
  - Feed Geckos at the liner entry: 0.8 mm³ at -22, 215 at -24, 769 at -26, 1536 at -28, 2449 at -30.
  - At -45: Geckos 10070 mm³, the 158.5 feed shaft 2302, and the 42 / 35.5 mm feed spacers 303 each.
  - `ball_feed_v4` (feed column, z -110..-15): only the two Geckos, at z -80..-48, which is their designed grip.
- **Column-to-hood handoff, in Fusion with the hood zeroed:** column ball (y 82.05) stepped up z -60..0 against the hood bodies rotated to each α, and against the flywheel (Rhinos, hub, sleeve). The flywheel first touches the ball at z -15 (1.7 mm³), the same at every α.
  - α 0: no hood contact up to z 0. α -5: hood from z -5 (19.5 mm³). α -8: hood from z -12.5. All of these come after the flywheel grips.
  - α -10: hood from z -30, 29 mm³ at -20 and 85 at -15, so the hood's lower edge meets the ball before the flywheel does.
  - α -12 / -14 / -15 / -20: hood from z -37.5 / -45 / -45 / -60; at -15 the peak is 648 mm³ at z -20, and at -20 it is 1655 mm³ at z -25, both with no flywheel contact.
  - Rough depth from cap volume: 85 mm³ is about 0.9 mm, 648 about 2.4 mm. Foam compliance and the Gecko push force are not modelled, so -10 needs a bench test.
- **Fusion state, reopened 2026-12-06:** the document shows version 3 (so the later saves did register), saved, with no pending changes, all timeline items healthy, 96 bodies, hood at 20.2. A script that zeroed the joint and ran checks in one call timed out and left the hood at 23.18; zeroing it in its own call worked. After the checks the hood was put back to 20.2 (pinion -92.77). The document was left open with that joint change unsaved.
- **Printed parts (cm³; bounding box in mm, not laid flat):**
  - hood 294.20 (164.5 × 146.0 × 97.8); side plate -x 99.51 (241.9 × 140.6 × 6.3); side plate +x 73.21; feed backstop 69.41; 96T 35.84 (Ø98 × 6.5); upper hub 29.49 (74.4 × Ø24); pinion 8.50; 44T 6.79; wheel sleeve 6.23; 40T 5.41; motor sleeve 5.24; 16T 0.80.
  - Overall envelope at α 0: 199 × 241.9 × 227 mm.

## Verification

Each section was drafted, then checked by an independent reviewer who tried to refute it. Main corrections:

- **Requirements:**
  - Gear force is 1.0 × the wheel force, not 1.5×.
  - The rpm for 5.2-7.0 m/s is a bounded range, not 4000-6000.
  - 6000 rpm can't be reached (5400 free, 1:1 chain).
  - Spin-up times now include the 96T driver.
  - The README top speed is 3295 rpm, not 3316.
- **DFMEA:**
  - Burst refuted (about 1 MPa); imbalance added.
  - The 0.70 mm gap is axial and constant, so a travel limit does nothing.
  - Servo hold refuted (margin 10× or more).
  - Gear guard raised to S 9 after the plate-height check.
  - Rows added for the motor sleeve and the missing coupons.
- **BOM:**
  - One chain pack, not two.
  - Sprocket split fixed.
  - Upper train is $29.95, not $26.
  - Standoffs, shafts and e-clip grooves updated for the 8 mm shift.
- **Final consistency and engineering pass on the assembled document:**
  - The 16T is 5 mm wide, not 6.5: the boss carries no teeth.
  - The wheel force must also reverse the ball's rolling backspin: 18.7 / 33.9 N, not 13.8 / 25.1, so the wheel slips across the whole band.
  - Printed gears need the cast/commercial Barth factor, and the idlers need a reversed-bending derating. Together these turn R-12 from Partial into Not shown: margin 2.3 static, below 1 with the Barth factors. They also add DFMEA row 1 and risk K-0.
  - Stored energy 7.5 J, not 7.4; hub unbalance 47 N (37.5 g hub); hood weight moment 0.24 N·m; inertia +85%; 13 mismatches, not 14.
- **Risks and checklist:**
  - Overspeed reframed around the unknown operating rpm.
  - Coupons need to cover all three mesh paths.
  - Tooth phase, not hood angle, is the unchecked mesh variable.
  - The servo ratio is 4.59 (124/27), not 4.77.
