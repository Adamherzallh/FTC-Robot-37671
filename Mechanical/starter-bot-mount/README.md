# Shooter + Transfer in the goBILDA Starter Bot (2026-27 mecanum), 2026-12-10

Everything comes from `build.py`. Change INSIDE (rail gap), SHEET or the nut sizes at the top and run `py build.py`.
CAD downloads (STEP + Fusion archive): GitHub release `cad-2026-12-11`, https://github.com/Adamherzallh/FTC-Robot/releases/tag/cad-2026-12-11
Pictures: fit-top.png, fit-full.png. Assembly: starter-bot-mount.step.

## Position
- Whole roller + Transfer + shooter group moved back 48 mm (6 rail holes) from the first placement in the chassis.
- Front guides: front edge was 42.6 mm ahead of the rail ends, now 5.4 mm behind.
- Roller shaft: 54.5 mm behind the rail ends, 92.5 mm above the floor.
- Each guide now runs out to its own rail: 43.6 mm wide (left was 31.5, right 27.7), 94.1 long, 114 tall, 0.5 mm gap to the rail.

## Take off the Starter Bot
Its intake, the 264 mm roller shaft, its shooter with both uprights and ramp sheets. The wheels, rails and both cross channels stay.

## Make
| File | How |
|---|---|
| laser/side-frame-left-6mm.svg, side-frame-right-6mm.svg | **6 mm birch ply**, drawn as seen from outside the robot, no kerf offset. Bearing holes are 14.0: cut one test hole first. The two front guide holes have only 1.75 mm of wood to the front edge: use washers and don't overtighten |
| laser/shooter-side-plate-minus-x-4mm.svg, shooter-side-plate-plus-x-3mm.svg | Shooter v6 plates as flat parts, both drawn as seen from +x: mark the top face when cut, it goes inward on the -x plate and outward on the +x plate. Thickness is fixed by the shooter: don't go thicker. Peg holes 3.9 for pressed 4x6 dowels (glue them on the -x plate, only 2 mm reaches the channel). +x needs a 14x20x1 shim under the feed bearing flange |
| laser/shooter-guide-pin-ring-4mm.svg | 8 mm ring, glued outside the -x plate round the 4 mm guide pin (replaces the printed boss). Pin hole 3.9 in plate and ring, test the press on scrap, glue the pin. Not strength checked, and ply holds the pin less stiffly than V6.md asks for |
| print/transfer-main-left, transfer-main-right, feed-connector, front-guide-left, front-guide-right | PETG, 4 walls, 25% cubic, tree supports, brim. Transfer halves lie on their flat outer side (print/last-5-parts-H2D-FIXED.3mf) |
| print/hood-wall, hood-body | replace the v6 ones |

## Rail holes used (4 mm, inner face; counted from the front end of the rail, first hole 8 mm in)
| Part | Distance from rail front | Height above floor |
|---|---|---|
| Guide, each side | 16, 32 mm | 36 and 68 mm at each |
| Side frame, each side | 200, 352 mm | 36 and 68 mm at each |
| Side frame, each side | 248 mm | 36 mm only |
| Side frame, each side | 264 mm | 68 mm only |

Take the four wheels off first. Screws go in from inside the rail, and the key reaches them through the matching hole in the rail's outer face.

## Hardware
- 12x M4 round standoff, 6 OD, **30.0 long** in CAD for a 264.0 rail gap. Measure the real gap, then cut to (gap - 204) / 2, about 0.1 under.
- 2x goBILDA 1201-0043-0002 motor mounts, flat side on the frame. Motor: 4x M4x8 each, heads sit inside the big hole. Mount to frame: 4x M4x12 each.
- 5 Transfer shafts 222 mm (were 216). The two outer belts and their pulleys sit 3 mm further out than with 3 mm frames.
- Standoffs: 12x M4x8 from the rail, 12x M4x12 from the frame. Arm standoffs: M4x12 from the frame. Guides to rail: 8x M4x14 + nut.
- Box to frame: 8x M4x16 + nut. Connector to Transfer: 8x M4x14 + nut. Shooter to connector: 10x M4x12 + nut.
- Hood joint M3x14 and gear case M3x25 are unchanged, now with 10 plain M3 nuts.
- M4 slots fit the 7 AF x 5 locknut, M3 slots a 5.5 AF x 2.4 plain nut. Nuts must go in before the parts are joined.
- Guide to side frame: 4x M4x16 + nut (6 frame + 5 guide + 5 nut; CAD draws M4x12, which is too short). Test one first: the box is close to the upper left nut. A 0.8 washer under the head leaves the screw about 1 mm short of the nut's far side: use M4x18 if the locknut doesn't grip.
- Intake shaft cut to 240 mm, 2x 8x14x5 flanged bearings, put in from the rail side of the guides.

## REV hubs
- One hub on the outside of each side frame, above the rail: Control Hub right, Expansion Hub left, USB side up. Holes 3.4 mm at 128 x 88 (REV drawing REV-31-1153-DR, same for the Control Hub).
- Each hub: 4x M3 standoff 15 mm, 4x M3x10 countersunk from the inside (countersink the wood, heads flush, fit them before the box goes on), 4x M3x14 + washer through the 9.7 mm hub corner.
- The left hub needs the Starter Bot's battery tray gone from the left rail. The right hub has about 11 mm to the drive motor at its motor-port end. Cables are not in the CAD.
- In the Fusion design `Robot - 6mm frames` (version 7) and robot-6mm-frames.f3d. full-robot-starter-bot.step is older: no hubs, no hub holes, no pods.

## Drive motors (Fusion design)
4x 5203-2402-0019 (312 rpm) from the goBILDA Starter Bot CAD, in their stock positions with mounts, bevel gears, axles and bearings. Each motor output is linked 1:1 to its wheel. Motor and mount screws are not in the design.

## Odometry pods (Fusion design only, not in the build guide)
2x goBILDA 4-Bar Odometry Pod, 32 mm wheel, 3110-0001-0002. Arm 7.9 deg below level, so the wheel just touches the floor with the 104 mm drive wheels. Pinpoint computer not placed.
| Pod | Where | Screws | Wheel contact point (Transfer frame, mm) |
|---|---|---|---|
| Forward | Inside the left rail, hole centre 216 mm from the rail front | 2x M4x10 down through the rail's top, on the two outer hole rows | x -54.7, y -158 |
| Sideways | Inside the rear cross channel, on its 4 mm holes 20 mm right of the robot centre line | 2x M4x10 from behind, 36 and 68 mm above the floor | x 69.6, y -1.7 (0.3 mm from the centre line) |

- No overlap with the rest of the CAD at ride height or with the wheel pushed fully up. Cables not in the CAD.
- For code: robot centre between the four drive wheel axles is x -110.4, y -2. The forward pod is 156.0 left of it, the sideways pod 180.0 behind it. Measure on the real robot.

## Outer side covers
One 3 mm plate down each side, over the tyres, hubs, rear motors and side frames. Material not chosen yet (clear polycarbonate or ply). Made by `side_covers.py`.
- **Move all four wheels 5 mm in first:** loosen the pinch screw on each wheel's clamping hub, slide wheel and hub 5 mm toward the rail, re-tighten. The wheel's inner face then sits 2.9 mm from the rail and the axle end 5 mm into the wheel's centre. Measure at least 2 mm to the rail screw heads and spin each wheel by hand.
- Cut laser/side-cover-left-3mm.svg and side-cover-right-3mm.svg (DXF too), drawn as seen from outside. 441 x 220 mm, 806 cm2 each before cutouts.
- Triangle truss cutouts (`side-cover-truss.png`): 64 mm triangles with 14 mm webs, a 12 mm solid rim round the edge and an 11 mm solid ring round every screw hole, R3 inside corners. About 30% of the plate removed (42 windows a side). Webs, rim and rings are set by `RIM, WEB, BOSS, TRI, RC` at the top of `side_covers.py`.
- Front end covers our intake: it reaches x -361, just inside the 18 in line (x -361.4; the lower intake channel's front face is 2.6 mm further forward) and z 140 over the raised intake, then rises to z 215 over the stowed servo arms (x -345 to -255). The arms swing inside the covers, with their flange tips 3.2 mm from the inner face.
- Outer face 226.7 mm from the robot centre line, 2 mm outside the moved tyres. Robot is 453.5 mm wide, limit 457.2. Bottom edge at z -5, 30.6 mm above the floor, so the top two thirds of each tyre is covered.
- Left side hangs on 7 points, right side on 6:
  - Hub corners (4 left, 3 right): take out the M3x14 hub screw and fit an M3 x 22 threaded stud (6 mm into the hub standoff, through the hub corner), then an M3 female standoff 97.1 mm long on the stud, clamping the hub corner. M3x8 + washer through the cover into each. The right hub's lower rear corner (x -16, z 49.5) keeps its stock M3x14: a standoff there would hit the right rear tyre.
  - Front point: M4 round standoff 121.7 mm from the side frame's outer face at x -184, z 96 (new 4.3 hole, already in the frame SVGs and build.py). M4x12 from inside the frame, M4x8 through the cover.
  - Intake point: M4 standoff 93.7 mm from the outer face of the intake's shaft support angle at x -340, z 61, below the arm sweep. The support angle's own fixing isn't known: check it's solid before using it.
  - Rail point: M4 standoff 43.7 mm on the existing rail hole at x -87, z 16 (rail centre row), nothing inside the channel there. M4x8 from inside the channel, M4x8 through the cover. Holds the bottom edge off the tyres.
- Rear end overhangs the last support by about 100 mm on each side: check it doesn't flap into the rear tyre.
- The hubs and wheels now come off only after their cover. Cables and the battery and power-switch spots are not in the CAD: cut access holes once they're placed.
- Fusion design version 19: no overlaps with the rest of the CAD, wheels and the intake arms over their whole swing included. Frames in Fusion don't show the new front hole.

## Servo gate
Holds the top ball at the start of the bend until you shoot. The finger comes up through the 20 mm gap between the two rear arms.
- Build steps: `../assembly-guide/build-guide.pdf`, steps 35 to 39. The finger goes on after the right box, and both 36T gears stay loose until the halves are joined, because they can't pass the gate.
- Cut laser/gate-plate-3mm.svg. Print print/gate-finger (PETG, 100% infill).
- 1x goBILDA 2000 series servo (torque version 2000-0025-0002 suggested), 1x servo block kit 3217-0001-2501.
- Plate goes between the right arm and its two upper standoffs, so those two are **53 mm, not 56** (plate is 3 mm). Third 53 mm standoff goes from the plate to the right side frame.
- 4x M4x10 plate to block, 4x M4x8 finger to the servo hub, 2x M4 (x10 plate, x12 frame) for the third standoff.
- Closed = 0 deg, open = tip 34 deg down. Set the hub spline so closed sits level before you screw on the finger.
- Config name suggested: `gate`. Code: stop the Transfer before closing, because the finger lifts into any ball sitting over the gap. Open before you run the Transfer to shoot.
- In CAD the closed finger blocks the 71.1 mm ball and the open finger doesn't touch it. Holding force and servo load not tested.

## Order
Step by step with pictures: `../assembly-guide/build-guide.pdf`, "Into the robot frame".
Nuts first. Fit motors to the mounts before the mounts go on the frames. Build Transfer, frames, shafts and belts as one unit, lower it in over the flat cross channel, then the rail screws, then the shooter.

## Checked in CAD
No overlap with the chassis, motors, belts, shafts or the hood from +5 to -45. Not checked: the real robot's rail gap, strength, print and cut fit, the battery and electronics positions, our own intake.
The shooter's lower flange holes are assumed, as before.
