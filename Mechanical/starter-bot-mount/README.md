# Shooter + Transfer in the goBILDA Starter Bot (2026-27 mecanum), 2026-12-10

Everything comes from `build.py`. Change INSIDE (rail gap), SHEET or the nut sizes at the top and run `py build.py`.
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
| laser/side-frame-left-3mm.svg, side-frame-right-3mm.svg | 3 mm sheet, drawn as seen from outside the robot, no kerf offset. Bearing holes are 14.0: cut one test hole first |
| print/transfer-main-left, transfer-main-right, feed-connector, front-guide-left, front-guide-right | PETG, 4 walls, 25% cubic, tree supports |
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
- 12x M4 round standoff, 6 OD, **33.0 long** in CAD for a 264.0 rail gap. Measure the real gap, then cut to (gap - 198) / 2, about 0.1 under.
- 2x goBILDA 1201-0043-0002 motor mounts, flat side on the frame. Motor: 4x M4x8 each, heads sit inside the big hole. Mount to frame: 4x M4x8 each.
- Standoffs: 12x M4x8 from the rail, 12x M4x8 from the frame. Guides to rail: 8x M4x14 + nut.
- Box to frame: 8x M4x12 + nut. Connector to Transfer: 8x M4x14 + nut. Shooter to connector: 10x M4x12 + nut.
- Hood joint M3x14 and gear case M3x25 are unchanged, now with 10 plain M3 nuts.
- M4 slots fit the 7 AF x 5 locknut, M3 slots a 5.5 AF x 2.4 plain nut. Nuts must go in before the parts are joined.
- Intake shaft cut to 240 mm, 2x 8x14x5 flanged bearings, put in from the rail side of the guides.

## Servo gate
Holds the top ball at the start of the bend until you shoot. The finger comes up through the 20 mm gap between the two rear arms.
- Cut laser/gate-plate-3mm.svg. Print print/gate-finger (PETG, 100% infill).
- 1x goBILDA 2000 series servo (torque version 2000-0025-0002 suggested), 1x servo block kit 3217-0001-2501.
- Plate goes between the right arm and its two upper standoffs, so those two are **53 mm, not 56** (plate is 3 mm). Third 53 mm standoff goes from the plate to the right side frame.
- 4x M4x10 plate to block, 4x M4x8 finger to the servo hub, 2x M4 (x10 plate, x8 frame) for the third standoff.
- Closed = 0 deg, open = tip 34 deg down. Set the hub spline so closed sits level before you screw on the finger.
- Config name suggested: `gate`. Code: stop the Transfer before closing, because the finger lifts into any ball sitting over the gap. Open before you run the Transfer to shoot.
- In CAD the closed finger blocks the 71.1 mm ball and the open finger doesn't touch it. Holding force and servo load not tested.

## Order
Nuts first. Fit motors to the mounts before the mounts go on the frames. Build Transfer, frames, shafts and belts as one unit, lower it in over the flat cross channel, then the rail screws, then the shooter.

## Checked in CAD
No overlap with the chassis, motors, belts, shafts or the hood from +5 to -45. Not checked: the real robot's rail gap, strength, print and cut fit, the battery and electronics positions, our own intake.
The shooter's lower flange holes are assumed, as before.
