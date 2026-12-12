# Our intake (as built), 2026-12-12

Modelled from photos, then corrected from a second video measured against a rule (IMG_9422). In the Fusion design `Robot - 6mm frames` (version 16) as the component `Team intake`, in front of the Transfer's own intake roller, which stays.
`team_intake.py` makes `team-intake.step` and `flower-arch-v2.step` (same frame as the Fusion design: front is -x, right is +y, floor z -35.64).

| Stowed | Deployed | Flower arch v2 (proposal) |
|---|---|---|
| ![](intake-stowed.png) | ![](intake-deployed.png) | ![](flower-arch-v2.png) |

## What moves
- **Height:** the whole fixed intake (roller, motor, chain, channels, support angles) sits 29 mm higher than first modelled, from the team: 50 mm wheels and just room for a Pollen under them. Servos, pivot and side flaps unchanged.
- **Fixed to the frame:** roller, wheels, drums, chain, motor, upper and lower channels, side flaps, servos and their blocks. The first model wrongly swung all of this.
- **Swings on the two servos:** a 144 mm goBILDA 1121 channel on each servo hub (28 mm from its rear end), and the white arch bolted to both channels.
- Joint `Intake arms (servos)`, axis x -294, z 90 along y. In Fusion **negative is forward**: 0 = standing up (stowed), -90 = flat, crossbar resting on the floor, +30 = leaned back for the start (the joint's rest pose). Joint limits -90 (flat on the floor) to +35; Fusion refuses angles outside them.

## What's in it
| Part | Size (mm) | Where |
|---|---|---|
| Roller shaft, 8 mm REX | 250 long | x -312, z 60.5 (96 above the floor): raised so a 71.1 mm Pollen just fits under the 50 mm wheels |
| Black wheels | 4x Ø50 (team) | y +105, +37, -36, -100 |
| Green printed drums | 3x Ø52 x 24 (scaled with the wheels; measure) | y +66, -8, -74 |
| Roller motor, goBILDA 5203 (rpm not known) | Ø36 x 112 | inside the upper channel, x -337.5, z 111 |
| Chain drive | 7T to 7T, 8 mm pitch, 1:1 | y +18 plane |
| Upper / lower channel | 384 / 240 long, 48 x 24 | z 86-134 / 36-84, lower front face x -363.6 (2.2 mm past the 18 in line) |
| Servos | 2x 2000 series on aluminium blocks | spline x -294, z 90 |
| Arm channels | 2x goBILDA 1121, 144 long, flanges outboard | y ±197..±221, inside the side covers |
| Arch legs | white printed, 4 thick, straight then bending forward | on the channels' outer faces |
| Arch crossbar | 390 long, 56 deep, 4 thick, 20 mm lip, 2 halves, gold studs | 124 mm ahead of the pivot |

## Flower arch v2 (proposal, hidden in Fusion)
Idea: let the drivetrain do the pull. Drop the bar flat behind the Pollen, then drive back so the lip rakes it over the Flower's lower ring to the roller.
- **Rake lip:** 28 mm tall, leaning about 12° away from the Pollen, so nothing hooks on the Flower (G415).
- **Shorter wall:** 47 mm instead of 56, which keeps the arm's widest sweep (at about 55-60°) about 9 mm inside the 24 in expansion limit. The current bar is only about 2 mm inside it.
- **Bar ends:** 30° x 20 mm lead-in chamfers.
- **Skids:** one row of Ø6 domes in place of the 2 stud rows.
- **Servo angles:** stow at +23 (leaned back), drive on the floor at -90, pull at -85 to -88.
- Only the crossbar changes. Legs, channels and bolts stay.
- `flower-arch-v2.step`. To see it in Fusion, turn on `Flower arch v2 (proposal)` and hide `arch crossbar` and `gold studs`.

## 18 in start size
- Fusion has a clear `18 in start box (clear)`: a 457.2 mm cube from the rear (x +95.8, the sideways pod screw heads) to x -361.4, centred on the robot, from the floor up.
- **Start pose: arms leaned back 30°.** The arch's front is then x -340, 21 mm inside the box (covers the ±8 mm pivot error). Top of the arch about 343 above the floor. No clashes from +35 to -90.
- At 0° (upright) the arch sticks 58 mm out of the box; 23° only just fits (1 mm). Set the servos' start position to the +30° lean, and check the servo can hold it (or add a stop).
- **Still outside:** only the lower intake channel's front face, by 2.2 mm in CAD (positions ±20 mm). Measure the real robot in a box.

## Checked in CAD (version 16)
- **Arms and arch:** swept at +23, 0, -45, -60, -85 and -90. No overlap with the robot, the side covers or the shooter. The only hits are between bodies inside the wheel model itself.
- **Side covers:** extended over the intake with no overlaps. The only hits are between bodies inside the REV hub models.

## Not verified, measure on the robot
- **Pivot:** x -294 is ±8 mm, judged from the wheel. The channels in the video suggest about -310. Measure hub to upper-channel front with a caliper.
- **Arm fit:** the arm channel clears the front tyre by only about 1 to 4 mm. The flange tips clear the covers by only 3.2 mm. Check both before cutting the covers.
- **Less certain:** the lip shape, the stud layout, the left servo's exact y, the servo travel, and the roller motor rpm.
- **Flower size:** the opening's width, its 10 mm lip and its depth aren't confirmed (manual figures only). A 390 mm bar may be wider than the opening.
- **v2 is untested:** print three lip heights (24, 28, 32) and try them on a real Pollen.
