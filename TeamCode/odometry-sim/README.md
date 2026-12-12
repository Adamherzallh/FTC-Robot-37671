# Odometry + auto simulator

Runs the robot's real `Localizer`, `AutoBase`, `RedAuto`/`BlueAuto` and `RobotConstants` against a simulated mecanum robot
(`sim/World.java`): the drive math is a copy of `RobotHardware.driveRobot`, and the pods and IMU are generated from the true motion.
`stub/` holds just enough fake FTC SDK classes to compile them on a PC.

Run: `.\TeamCode\odometry-sim\run.ps1` (needs a JDK). It prints:
- Localizer tests: forward, strafe, spin, arcs, 60 s of random driving. Ideal pods, pods reading 2% short, pod offsets 10 mm wrong.
- All 4 autos (red/blue x 2 start spots, shooting on): where the robot shot from, where it parked, closest it came to a wall.
- `autos.csv`: true pose and odometry pose every loop, for plotting.

What it can't tell you: real pod signs, IMU orientation, wheel slip on the field mat, motor directions, field positions.
Those are the `[VERIFY]` items in `RobotConstants` and the bring-up steps in `TeamCode/ROBOT-CODE.md`.
If you change `RobotHardware.driveRobot`, copy the change into `sim/RobotHardware.java`.
