# Robot code

All tunables: `RobotConstants.java` (each tagged CAD / PLACEHOLDER / VERIFY). Nothing here has run on the real robot.

## Driver Station config

| Name | Hub / port | Type |
|---|---|---|
| left_front_drive | Control Hub motor 0 | goBILDA 5203 (312 rpm) |
| left_back_drive | Control Hub motor 1 | same |
| right_front_drive | Control Hub motor 2 | same |
| right_back_drive | Control Hub motor 3 | same |
| flywheel | Expansion Hub motor 0 | 5203-2402-0001 (6000 rpm), encoder on its port |
| intake | Expansion Hub motor 1 | 5203 1620 rpm; encoder port 1 = forward pod |
| transfer | Expansion Hub motor 2 | 5203 1620 rpm; encoder port 2 = sideways pod |
| hood_servo | Control Hub servo 0 | Servo (goBILDA 2000-0025-0003) |
| gate | Control Hub servo 1 | Servo (goBILDA 2000-0025-0002) |
| imu | Control Hub built-in | IMU (BHI260AP) |

Pods: which motor port each reads through is `FWD_POD_ON_INTAKE_PORT` / `SIDE_POD_ON_INTAKE_PORT`.

## Controls

Gamepad1 (driver): left stick translate, right stick turn, LB hold = slow, A = toggle field-centric, B = reset field-centric forward.
Mechanisms also on gamepad1 for one driver: RT intake, LT reverse, X flywheel toggle, RB shoot one, Y shoot all, D-pad L/D/R = preset close/mid/far, Back = cancel shot.

Gamepad2 (mechanisms): RT intake in (runs intake + upper Transfer), LT reverse, A flywheel on/off, D-pad L/D/R preset close/mid/far, LB/RB rpm trim -/+50, left stick Y hood trim, X shoot one, Y shoot all (4), B or D-pad up cancel, Start toggle gate manually.
Both controllers rumble when the flywheel reaches speed. Field-centric forward = away from your alliance wall.

## Autos ("Red Auto", "Blue Auto")

INIT (gamepad1): D-pad left/right = start spot (audience side / rear side; names are per alliance, blue is rotated 180 deg), D-pad up = target CELL (audience/rear), A = shoot preloads or park only. Telemetry shows the poses.
Run: spin flywheel (MID preset) while driving to the shoot spot, aim at the CELL, shoot 4 preloads (gate open -> feed -> stop Transfer -> gate close), drive to the park pose (off the wall, partly in LOADING ZONE), stay still. Pose is saved for TeleOp; TeleOp is preselected.
Blue = red rotated 180 deg (`BLUE_IS_ROTATION_OF_RED`; set false for mirror).

## First power-on checklist

1. Wheels off the ground. Drive each motor alone: every wheel must roll forward for forward stick. Fix `DIR_*` (bevel pairs flip things). Then check strafe left and turn CCW.
2. IMU: rotate robot CCW by hand; heading in telemetry must increase. If wrong or drifting, fix `IMU_LOGO`/`IMU_USB`.
3. Pods: push robot forward 1 m, x must increase about 39.4 in (else flip `FWD_POD_SIGN`, adjust `POD_SCALE_FUDGE`). Push left: y increases (`SIDE_POD_SIGN`). Spin in place 10 turns: pose should return near start (checks pod offsets).
4. Intake/transfer directions (pod counts are direction-compensated, so this does not affect step 3) (`DIR_INTAKE`, `DIR_TRANSFER`). Check transfer current in telemetry, set `TRANSFER_CURRENT_LIMIT_A`.
5. Gate: closed must be fully closed, open = 34 deg. Fix `GATE_CLOSED_POS`, `GATE_OPEN_SIGN`. Confirm the Transfer stops before the gate closes.
6. Hood: find real min/max, set `HOOD_MIN/MAX` and the three `PRESET_HOOD` values.
7. Flywheel: positive velocity must spin the right way (`DIR_FLYWHEEL`). Tune `FLYWHEEL_P/I/D/F`, `AT_SPEED_*`, then the preset rpm on the field.
8. Auto: first run "park only" (A off), then shoot. Measure start tile, shoot spot, LOADING ZONE x (`PARK_X`), CELL positions, `SHOOTER_YAW_OFFSET_DEG` (180 = the shooter fires out the rear, which is what the mech docs say; check on the first shot), and which CELL is up. If the robot does not reach the shoot spot in time, auto skips the shot and parks.

## Placeholders / untested

- Everything above; the whole thing is only compile-tested.
- Field frame, symmetry, start spots, shoot spot, CELL positions, park pose: inferred, not in the manual text.
- Number of balls needed to TIP the HIVE is unknown; the auto just shoots the 4 preloads.
- Shot timing is timed (no ball sensor): `FEED_PER_BALL_S`, gate times, recovery.
- Servo PWM range 500-2500 us assumed for both servos.
- Flywheel PIDF, speeds, drive/go-to-pose gains, current limit, intake/transfer powers.
