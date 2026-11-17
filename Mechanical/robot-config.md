# Current robot config (used by `MecanumTeleOp`)

What the TeleOp reads now. These names differ from the planned ones in [README.md](README.md); if the robot moves to the planned names, change the strings in code too. "?" = not confirmed yet.

| Device | Hub / port | Config name | Type in config | Code settings | Notes |
|--------|------------|-------------|----------------|---------------|-------|
| Front-left drive | Control Hub, port ? | `frontLeft` | ? | REVERSE, BRAKE | Mecanum |
| Front-right drive | Control Hub, port ? | `frontRight` | ? | FORWARD, BRAKE | Mecanum |
| Back-left drive | Control Hub, port ? | `backLeft` | ? | REVERSE, BRAKE | Mecanum |
| Back-right drive | Control Hub, port ? | `backRight` | ? | FORWARD, BRAKE | Mecanum |
| Intake motor | Expansion Hub motor 0 | `intakeMotor` | goBILDA 5202/3/4 (exact ratio ?) | L2 = full power, BRAKE | An earlier "can't find intakeMotor" error means the active config lacked this name |
| Shooter motor | Expansion Hub motor 1 + encoder 1 | `shooter` | goBILDA 5202/3/4, 6000 RPM 1:1 (28 counts/rev) | R2 = hold target RPM (start 2400, D-pad ±100, 1000-3000), FLOAT, coasts when released. Gamepad rumbles and telemetry says READY within ±50 RPM (drops out past ±100) | 95 mm solid wheel, ~5 mm ball compression. Motor power and encoder must be on the same port number (1), or the hub's speed loop runs away. Tune RPM on the field |
| CR servo | Expansion Hub servo 1 | `intakeServoRight` ? | CR servo | R1 = full power, REVERSE | Config name not confirmed: a mismatch crashes at init |
| Forward odometry pod | Expansion Hub encoder 2 | `odoForward` | DcMotor (encoder only) | Encoder FORWARD, 9889 ticks per 50 cm | Sign and scale unverified |
| Strafe odometry pod | Expansion Hub encoder 3 | `odoStrafe` | DcMotor (encoder only) | Encoder FORWARD, 10119 ticks per 50 cm | Sign and scale unverified |
| IMU | Control Hub (built in) | `imu` ? | REV internal IMU | Logo RIGHT, USB FORWARD | Hub was moved: re-check orientation |
| Webcam | USB | `Webcam 1` | Webcam | 1280×720 MJPEG, AprilTag | DS warns no camera calibration |

**Odometry pod offsets:** forward pod -(47/2 - 7) cm, strafe pod -(50/2 - 9) cm from robot centre (robot 47 × 50 cm). Signs unverified; check with Pedro's TwoWheelTuner.

**Return-home field map (BIOBUZZ 2026-27, Competition Manual section 9):** 365.75 × 365.75 cm inside the walls (144 in), start at (40, 40) cm facing 45°. One obstacle: the HIVE Structure, base 125.65 × 98.95 cm (49.46 × 38.95 in) at field centre, modelled as a solid block x 133.40-232.35, y 120.05-245.70 so routes never pass between its legs (the CELLs hang there and their clearance isn't given). The 125.65 cm side runs red wall to blue wall; if planner X runs red to blue, swap the X and Y ranges. The 4 wall-mounted FLOWERs are left to the wall margin; check their depth from the wall.

**Code layout:** `Robot.java` holds the hardware names, calibration, field map, A* planner and route driving; `MecanumTeleOp` (Mecanum Drive) and `MecanumAuto` (Mecanum Auto) both use it, so change calibration in one place only.

**TeleOp extras:** L1 = slow mode (40% drive). SQUARE drives the route back to START, then turns in place to the 45° start heading. Mid-route it only turns in place if more than 10° off and clear of walls and the HIVE; it turns until within 3°. If a turn gains less than 1° in a second, the return stops with "not turning" (turn power too low, or IMU sign flipped). A SQUARE press during INIT is ignored.

**AUTO (`Mecanum Auto`):** spins the shooter to 2400 RPM while driving to `SHOOT_SPOT` (80, 80), aims at BLUE for up to 2 s, feeds with the R1 servo and L2 intake together for 4 s (only while the shooter is READY), then parks at `PARK_SPOT` (40, 120). It shoots only if it reached the shoot spot and centred BLUE; otherwise it skips shooting and parks, and the "Done" line says why. Both spots are placeholders near START: measure real ones and set them in `MecanumAuto.java`.

**AUTO → TeleOp hand-off:** a TeleOp started within 60 s of AUTO ending (practice too) starts from where AUTO ended; INIT shows "Start pose: where AUTO ended". If you put the robot back at START, wait a minute before pressing START.

**Creep power (measure):** in TeleOp hold L1 and push the left stick slowly forward, sideways and diagonally; note "Drive power F/S/T" when the robot starts to move. Set `MIN_RETURN_POWER` (now 0.15) to the largest F + S seen + 0.03. Do the same with the right stick for `MIN_RETURN_TURN_POWER` (now 0.10): T + 0.03. "No progress" or "not turning" stops mean these are too low.

**BIOBUZZ manual checks (TU09):**
- R102: starting size must fit an 18 in (45.7 cm) cube; R105: max 18 × 24 × 29 in during the match. The robot is recorded as 47 × 50 cm, which is over 18 in on both sides. Measure it; if it really is that size it won't pass inspection.
- G304: the start must touch the wall, be outside the LOADING ZONE, on your alliance side. Measure that pose and set `HOME` / `START_HEADING_RAD` to it (the planner accepts a wall-touching HOME).
- G407: hold at most 4 POLLEN at a time; the intake has no limit in code.
- R704: don't open Camera Stream on the Driver Station during matches.
- R501/R502: record drive motor and CR servo part numbers to show they're legal.
- Auto-aim only knows BLUE clusters; a red-alliance match needs a colour switch.

**Still to confirm:** drive motor ports, servo and IMU config names, which saved config is active, exact gear ratios on the goBILDA motors (motor labels), odometry signs and scale.
