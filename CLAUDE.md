# FTC-Robot

Our FIRST Tech Challenge robot: code and mechanical work in one repo.
The user is the team's **mechanical lead**, so expect hardware questions
(drivetrains, intakes, lifts, gearing, motor/servo choice, CAD, wiring) as
often as code ones.

## How to explain
- Code: just list the changes; assume Java/FTC knowledge, skip the why unless asked.

## Layout
- `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/` - our OpModes go here.
- `FtcRobotController/` - FIRST's SDK app. Don't edit; copy samples out of
  `FtcRobotController/src/main/java/org/firstinspires/ftc/robotcontroller/external/samples/` into TeamCode instead.
- `Mechanical/` - mech design notes and the problem log (see its README).

## SDK
- FTC SDK v12.0, cloned from FIRST-Tech-Challenge/FtcRobotController.
- Remote `upstream` = FIRST's repo. Update with `git pull upstream master`.
- Remote `origin` = our private GitHub repo (published from GitHub Desktop).

## Build / deploy
- Build: `.\gradlew.bat assembleDebug` (works; ~1-2 min clean).
- Deploy: from Android Studio with the Control Hub connected over USB or Wi-Fi.
- `local.properties` points at the Android SDK; it's git-ignored.
- Repo lives on OneDrive. If a build fails with locked files, pause OneDrive sync.

## Code <-> mechanical
When a mechanism changes, update both sides: hardware map names in the
Driver Station config must match the strings in `hardwareMap.get(...)`, and
motor direction, encoder counts per rev, and gear ratios in code must match
the build. Record those numbers in `Mechanical/README.md`.
