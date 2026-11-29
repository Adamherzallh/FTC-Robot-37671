# Feed wheel (shooter v2)

A powered Gecko wheel under the flywheel lifts the ball into the flywheel. It's added by **drilling the existing side plates**; no plate is reprinted. The hood is unchanged. CAD: `build_feed_v3()` and the related functions at the end of [build_v3.py](build_v3.py).

## Layout (x = shaft axis, y/z from the flywheel axis)
| Item | Value |
|---|---|
| Ball column | Straight up at y 82.05 (the `ball_v3` path at α 0). The ball rides a printed backstop on its +y side, with the face at y 117.6. |
| Wheel | 2× goBILDA 3613-4008-0032 Gecko (Ø32, 8 mm REX, 30A) side by side on the lane centre (x −49..−19) |
| Feed shaft | (y 33.50, z −63.73). 8 mm REX, 158 long (x −117.8..40.2). |
| Squeeze | 3 mm, wheel against ball against backstop. The wheel grips the ball from z −80 to −48. The flywheel takes it at about z −16. |
| Gap to flywheel | 8 mm (wheel to Rhino) |
| Drive | 1:1 chain from the flywheel shaft. A second 14T 3302-4008-0014 sits outboard of the first (plate x −106.6..−103.8, hub outboard). 32 links at exactly 72.0 mm centres. The chain runs 2.8 mm outside the flywheel chain. |
| Flywheel shaft | Now 158.8 long (x −117.8..41). The −x e-clip moves to x −115.3. |
| Feed shaft stack | e-clip −115.3, sprocket and hub −114.6..−103.8, spacer 14.8, bearing −89..−84 (flange out), spacer 35, wheels, spacer 50, bearing 31..36 (flange out), spacer 1, e-clip 37. Spacers are printed, Ø10 with an 8.2 bore. |
| Backstop | Printed bar between the plates, x −82..29, y 117.6..138, z −90..−52, with a 4 mm lead-in chamfer at the bottom. Two M4 heat-set inserts in each end. |

## Holes to drill (both side plates; same y, z on each)
| Hole | Where (y, z) | Size | Plate part |
|---|---|---|---|
| Feed bearing | 33.50, −63.73 | Ø14, light press for a 1611 bearing, flange on the outer face | front half |
| Backstop | 131, −82 and 131, −60 | Ø4.3 (M4 clearance) | rear half |

**How to drill:**
- Keep each side plate spliced (front half, rear half and splice plate bolted together). The jig locates on front-half features, but its backstop holes land in the rear half.
- Print `print/feed-drill-jig.stl` and `print/feed-jig-plug.stl`.
- Lay the jig on the plate's **inner** face. Drop the plug through the jig into the 2 mm bearing recess of the flywheel bore, and bolt the jig with M5 through standoff hole 1 at (−40, −80).
- Drill Ø4 pilots through the jig. Flip the jig over for the other plate.
- Open the feed hole up with a step drill to Ø13.5, at low speed, backed by scrap wood.
- Wick thin CA glue into the bore wall: it's mostly infill. Let it cure, then take it to Ø14.0 with the step drill.
- Press the bearing in. If it's loose, glue it with CA or epoxy. The flange plus the e-clip stack hold it axially.

## Skill checks
- **machine-element-sizing**
  - **Shaft:** DE-Goodman with Ma 1500 N·mm and Tm 400 N·mm. Kf 1.5 at the bearing seat (the e-clip grooves are at the shaft ends, where the moment is about 0). This needs d ≥ 6.1 mm, and the shaft has 8 (7.0 across flats), so it passes. Hand check: 61 MPa against Se/n 102 MPa.
  - **Bearing:** ISO 281, 75 N radial × af 1.5 at 6000 rpm gives 640 h, against a 200 h target, so it passes. C = 800 N is **assumed**; goBILDA doesn't publish it.
- **tolerance-stackup**
  - **Chain centres:** jig ±0.25, plus bearing shift in the drilled bore, plus new chain +0.15%. Worst case is −0.68 to +0.25 mm against a spec of −0.8 to +0.3, so it passes. The mean is 0.2 mm slack (about 2 mm sag). **Hand layout at ±0.5 fails**, so use the jig.
  - **Squeeze:** worst case is 1.55 to 4.30 mm and RSS is 2.27 to 3.58, against a spec of 1.5 to 4.5, so it passes. Ball Ø tolerance is 59 % of the variance. To tune the squeeze, reprint the backstop thicker or thinner.
- **dfm-review:** manufacturable with the steps above.
  - Drilling Ø14 into printed plates cuts into infill, so consolidate the bore with CA.
  - Drill pilot-first through the jig, because a big twist drill wanders and grabs in PLA.
  - Edge distances are fine: the nearest edge is the splice plate at y 125, 2 mm from the M4 heads.

## CAD checks (Fusion)
- **`check_v3()`:** no new clashes. The feed chain overlapping its sprockets is the same known envelope overlap as the flywheel chain. The hood sweep from α −45 to +5 clears every feed part.
- **`contacts_v3()`:** none floating.
- **`ball_feed_v3()`:** a ball up the y 82 column touches only the Gecko wheels (z −80..−48) and clears the backstop.
- **`ball_v3()`:** now reports Gecko hits at every α. Its inlet tail runs 125 mm straight down, through the feed wheel. That's expected. At α −30 and −45 it also hits the feed shaft and spacers, because those test columns sit at y 56–70, not y 82.

## Fusion rebuild
Run these in order:
1. `_cleanup_motion()`
2. `remove_comp('Flywheel')`
3. `remove_comp('Side Bearings')`
4. `build_flywheel_v3()`
5. `build_feed_v3()`
6. `build_feed_jig()`
7. `build_motion_v3()`
8. `feed_motion_v3()`
9. `apply_colors_v3()`
10. `export_feed_stls()`

`build_motion_v3()` deletes the feed joint, so `feed_motion_v3()` must come after it. Rebuilding the plates drops the drilled holes; run `drill_plates()` again.

## Still open
- **Flywheel sprocket hub:** the feed chain envelope (x −109.2..−101.2) overlaps the first flywheel sprocket's clamping hub by 2.6 mm along the shaft. That hub's Ø20 is a placeholder. Check that the real 3302 hub stays inside the chain's inner radius of about 14 mm before cutting the shafts. If it doesn't, add a spacer between the sprockets; that lengthens both shafts and the 14.8 spacer, but the holes don't move.
- **Gecko width:** `GECKO_W` = 15 is a **placeholder**, because goBILDA's page doesn't list it. Measure the wheel and set the printed spacer lengths from it.
- **High hood angles:** the ball column at y 82 only clears the hood liner tip at α ≥ about −10 (launch under about 25°). Higher angles need the feed reworked; that's a separate issue, and the feed wheel doesn't fix it.
- **Chain guard:** extend it over both chains.
- **Speed:** the Gecko runs at flywheel speed, up to 6000 rpm (10 m/s surface). goBILDA gives no speed rating. Spin it up without balls first.

## Buy list
- 2× 3613-4008-0032 Gecko wheels
- 2× 3302-4008-0014 sprockets
- 2× 1611-0514-4008 bearings
- 4× 2106 e-clips
- 2× 8 mm REX shafts of 158 mm or more, one for the feed shaft and one for the new longer flywheel shaft
- 32 links of 3308 chain
- 4× M4 heat-set inserts, 4× M4×12 button-head screws

## Print list
- `feed-backstop.stl`: lay it on its 20 mm × 111 mm back face, PLA or PETG, 4 walls.
- `feed-drill-jig.stl` and `feed-jig-plug.stl`
- 4 spacers: 14.8, 35, 50 and 1 mm, Ø10 with an 8.2 bore. Make them from `parts/shaft-spacers.js` once the Gecko width is known.
