# Mechanical

Design notes for the robot. Keep CAD in Onshape/Fusion and link it here.
Big CAD/STL exports don't belong in git.

## CAD
- Main assembly: _(link)_
- Drivetrain: Fusion, Adam's hub > FTC Robot > `Strafer V4.1` (goBILDA's 3209-0001-0004 V4.1 STEP, unmodified)

## Subsystems
Fill in as the robot takes shape. Code reads these values, so keep them current.

| Subsystem | Motors / servos | Config name | Gear ratio | Notes |
|-----------|-----------------|-------------|------------|-------|
| Drivetrain | 4x goBILDA 5203 Yellow Jacket, 312 RPM (19.2:1, 537.7 counts/rev at output) | `left_front_drive`, `left_back_drive`, `right_front_drive`, `right_back_drive` | 1:1 steel miter gears (90°) to 96mm mecanum | Strafer Chassis Kit V4.1 (3209-0001-0004), ~5.1 ft/s theoretical. Motors and wheels confirmed from goBILDA's kit page. Planned, not built. Left side motors reversed in code. Rollers make an X seen from above. |
| Intake | 1x 5203 (1150 RPM suggested, not chosen) | `intake` (planned) | 1:1 belt (placeholder) | Block-out only, in `Strafer V4.1`. 8x 2" x 1" compliant wheels on an 8mm shaft between the rails, axis 88.6mm above floor, just inside the frame front. Roller bottom 63mm up, so ~13mm squish on 3" Pollen. Side plates start at x=134mm to clear the drive shaft collars. Floor hopper behind it (3mm walls, 5mm off the floor, back wall at the middle crossmember) holds 2 rows of 3. Built by Fusion script `StraferIntake`; check with `ClashCheck`. |
| Lift / arm |  |  |  |  |

## Printed parts
Generators live in [parts/](parts/); run `node <file>.js` to make the STL.

| Part | What it does | Print | Fit notes |
|------|--------------|-------|-----------|
| [rex-hex-sleeve](parts/rex-hex-sleeve.js) | Puts 1/2" hex AndyMark compliant wheels on a goBILDA 8mm REX motor shaft (24mm long). 23mm long, 20mm flange on the motor side. | Flange down, PETG/nylon, 100% infill | Bore 7.25 flats / 8.25 tips, hex 12.6 AF. Press onto shaft over a 1mm 8mm-ID spacer so the flange doesn't rub the gearbox. Untested. |
| [turret-ring-pulley](parts/turret-ring-pulley.js) | 80T HTD 5mm ring for the turret, driven 5:1 by a 16T pinion on a 312 RPM motor. Ø100 bore so balls feed up through it, 6x M4 on a Ø112 circle, stop tab reaching r 82 for the ±135° hard stop. 14.5mm tall. | Tab flange down, PETG/nylon, 0.16mm layers, 5-6 walls, 40% infill, no supports | Tooth form approximates HTD. Print a wedge and test it on the real belt first (raise `GROOVE_CLEAR` if it binds). Untested. |

## Problem log
Open and solved mechanical problems: [issues.md](issues.md)
