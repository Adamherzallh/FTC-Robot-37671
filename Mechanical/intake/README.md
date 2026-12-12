# Our intake (as built), 2026-12-12

Modelled from photos and a short video of the real robot, measured against a steel rule. In the Fusion design `Robot - 6mm frames` (version 9) as the component `Team intake`, in front of the Transfer's own intake roller, which stays.
`team_intake.py` makes `team-intake.step` (same frame as the Fusion design: front is -x, right is +y, floor z -35.64).

![Team intake in Fusion](team-intake.png)

## What's in it
| Part | Size (mm) | Where |
|---|---|---|
| Roller shaft, 8 mm REX | 250 long | x -312, z 31.4 (67 above the floor) |
| Black wheels | 4x Ø40: 2 narrow (14 wide), 2 end wheels with spoked boss (21-24 wide) | y +105, +37, -36, -100 |
| Green printed drums | 3x Ø42 x 24 | y +66, -8, -74 |
| Clamp hub, collar, 3 yellow rings | | on the shaft |
| Roller motor, goBILDA 5203 (rpm not known, label taped over) | Ø36 x 112 + output shaft | inside the upper channel, x -337.5, z 82 |
| Chain drive | 7T to 7T printed REX sprockets, 8 mm pitch chain, 1:1 | y +18 plane |
| Upper channel | 384 long, 48 x 24 | z 57-105 |
| Lower channel | 240 long, 48 x 24 | z 7-55, front face x -363.6 |
| Bearing plates + support angles | | each end of the shaft |
| Servos | 2: goBILDA 2000-0025-0002 (left), a grey 2000 series (right), on aluminium blocks | axis x -318, z 88 |
| End plates on the servo hubs | 145 x 48 | outside the rails, above the front wheels |
| White printed arch (for the Flower) | crossbar 340 wide, 2 halves, legs on the end plates | drawn swung forward |
| White side flaps | 2, curved bottom edge | just ahead of the front wheels |

## Motion
- Joint `Intake pivot (servos)`: everything except the two servos and their blocks turns on the servo axis (x -318, z 88, along y): roller, channels, motor, chain, end plates, arch and side flaps.
- Drawn at 0 deg with the arch swung forward (crossbar at x -488, about 125 mm past the 18 in front line). Turn the joint to see other poses.

## Checked
- No overlap with the rest of the CAD at 0 deg (one 1 mm overlap of the left support angle with the rail was fixed).

## Not known, measure on the robot
- Absolute x and z of everything: about +-20 mm. Wheel and drum diameters about +-2.
- How the support angles and servo blocks fix to the frame, and whether the roller really pivots with the servos (modelled that way, per the team).
- Motor model and rpm, chain link count and tensioning.
- Arch shape and its pose at the start of a match; servo travel.
- Whether the robot fits 18 in long with the intake folded.
