# shooter v2 (V3 layout)

> **The newer v4 layout is described in [V4.md](V4.md). The sizes below are V3.**

Fusion design `shooter v2`. [build_v3.py](build_v3.py) builds everything. It loads [build_addons.py](build_addons.py) for the helpers, ring gear, servo, cartridge and plates, then overrides the layout with real goBILDA sizes. To use it, exec `build_v3.py` in Fusion, then run `build_v3()`, `build_motion_v3()` and `apply_colors_v3()`. The checks are `check_v3()`, `contacts_v3()` and `ball_v3()`.

The original hand-modelled wheel and shaft are kept, hidden, as `REF original flywheel`. The original hood was deleted by mistake during the rebuild. It's still in the document's version history, in the saves from before the V3 layout.

CAD only. Not built or tested.

Frame: x is the shaft, +z is up. The ball enters at the bottom of the hood and fires toward −y. Hood angle α = 0 is the modelled position; travel is α −45..+5, about 63° to 13° launch.

## Real sizes used
These are goBILDA drawings and spec sheets, each checked by a second source. The motor and bearing were also measured from goBILDA's STEP in Strafer V4.1.

| Part | Size |
|---|---|
| 5203-2402-0001 (6000 RPM) | 107.5 face to encoder back (107.7 used, for rounding). Ø36. Shaft 23.5 past the face. M4 holes on a 16 mm square. |
| 1611-0514-4008 flanged bearing | 8 mm REX bore. Ø14 body, 5 overall, flange Ø15 × 1. |
| 1309-0016-4008 sonic hub | Ø32 × 8, REX bore |
| 3614-0014-0096 Rhino | Ø96 × 32, Ø14 round bore |
| 3302-4008-0014 sprocket | 14T, 8 mm pitch. PD 36, OD 39.9. 2.8 plate, 10.8 long with hub. |
| goBILDA chain | 8 mm pitch (05B). **Not #25.** |

## Shaft stack (x, mm)
Every part touches its neighbour: `contacts_v3()` reports none floating.

| x | Part |
|---|---|
| −115.3..−114.6 | E-clip |
| −114.6..−103.8 | 14T sprocket for the feed wheel chain (hub outboard) |
| −103.8..−93 | 14T sprocket (hub outboard) |
| −93..−89 | Spacer Ø10 |
| −89..−84 | Bearing, flange on the outside of the −x plate (plate −88..−82) |
| −84..−80 | Spacer |
| −80..−75 | Bearing in the −x hood plate (plate −79..−73) |
| −75..−68 | Stepped spacer (printed), Ø10 through the plate and a Ø20 face on the wheel |
| −68..−4 | 2× Rhino, bolted together |
| −4..4 | 1309 sonic hub (drives both wheels, through-bolted) |
| 4..7 | Spacer |
| 7..12 | Bearing in the +x hood plate (plate 5..11) |
| 12..31 | Spacer, 19 mm |
| 31..36 | Bearing, flange on the outside of the +x plate (plate 29..35) |
| 36..37 | Spacer, then E-clip 37..37.7 |

- **Shaft:** 8 mm REX, 158.8 long (x −117.8..41), lengthened from 148 for the feed wheel sprocket. Cut it from a longer goBILDA REX shaft.
- **Spacers:** Ø10 steel (goBILDA 1522-style), clear of the bearing outer races.

## Hood (new, printed)
- **Body:** one solid part. Two 6 mm sector plates, each with a boss round its bearing. A curved liner joins them across the full lane.
- **Squeeze:** the liner surface is at r 114.6, which gives **4.5 mm squeeze** (gap 66.6 to the Ø96 wheel), built in. There's a 10° lead-in at the entry.
- **Stiffness:** two ribs on the back of the liner (r 120..124). The plates reach r 122, so the ring gear is backed right to its tooth root.
- **Support:** 2× 1611-0514-4008 bearings on the flywheel shaft. Their flanges sit on the outer faces, so the hood is held axially.
- **Lane:** 78 mm between the plates (x −73..5), so a Ø71.1 ball has 3.45 mm each side.
- **Guide groove:** on the −x plate's outer face, r 110, 15..65°. The pin on the −x side plate is the hard stop at α +5 and −45.

## Drive and frame
- **Side plates:** 6 mm, printed, **111 mm apart** inside. Each is split at y 100 into a 235 and a 75 mm half, joined by a 6 mm splice plate on the outside with 6× M4 (heads flush in Ø8 counterbores on the inside). That's set by the real motor length: 107.7 + 3.3 clearance.
- **Motor:** 5203 1:1 between the plates, under the front at (−84.85, −84.85). Its face is on the −x plate, with 6 mm slots for tension.
- **Chain:** 1:1, 14T/14T, **44 links at exactly 120 mm** centres. Cut it from 3308-0008-1000 chain (1 m). The chain runs 2.4 mm outside the −x plate.
- **Tie-rods:** 3× 12 mm hex M5 standoffs, 111 mm long.
- **Hood drive:** unchanged. 124T m2 ring gear (x 11..17) and 26T pinion (x 13..17), 4.77:1. The servo cartridge moved +6 mm, and its legs now run x 8..29 to the +x plate.

## Motion and colours
- **Joints:** `SV2 Flywheel`, `SV2 Hood` (limits −5..45 joint, which is α +5..−45), `SV2 Pinion` and `SV2 Motor`.
- **Links:** chain 1:1, and hood gear 26:124 with the pinion turning the opposite way.
- **Loop:** [ShooterLoop](ShooterLoop/), installed in Fusion's Scripts folder. It still works with this layout.

## Checks (all passed in Fusion)
- **Static:** no clashes. The only overlaps are the chain envelope on its sprockets and the servo body/tabs, which are one part.
- **Hood swing:** the hood and ring gear were rotated through α −45, −30, −15 and +5 against every part. No clashes. The ring and pinion stay in mesh through the travel (no interference at +5, 0, −20 and −45).
- **Contact:** every body touches at least one other body.
- **Ball:** a Ø71.1 ball along the squeezed path at 5 hood angles is clear of all fixed parts.
- **Timeline:** healthy.

## Feed wheel
A Gecko feed wheel sits under the flywheel. It's chain-driven 1:1 from the flywheel shaft and fitted by drilling the existing plates, which needs a longer flywheel shaft (158.8). See [FEED-WHEEL.md](FEED-WHEEL.md).

## Still open
- **Servo:** goBILDA's drawing says 39.7–40.3 × 20, 39.9 tall including the spline. The model uses a slightly bigger 40 × 20 × 42.5 envelope, which is conservative. Tab hole pitch and thickness are still from the STEP (https://www.gobilda.com/content/step_files/2000-0025-0003.zip).
- **Wheels:** check the Rhino web bolt pattern against the 1309 hub's 16 mm pattern for through-bolting both wheels.
- **Sprocket hub:** the clamping-hub OD (20 used) is a placeholder.
- **Chain:** at 3000+ RPM it's loud, so add a guard.
- **Weight:** the hood is about 184 cm³ solid. Print it at about 30% infill with 4 walls, or add lightening holes.
- **Pinion:** a 4 mm m2 face. Print it in nylon or use metal. The 25T spline bore (tip Ø6.0, root Ø5.4) is a best guess: test-fit and tune.
