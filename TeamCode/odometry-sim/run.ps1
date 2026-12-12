# Runs the odometry/auto simulator on the REAL Localizer, AutoBase, RedAuto/BlueAuto and RobotConstants.
# Needs a JDK (java/javac on PATH). Usage:  .\TeamCode\odometry-sim\run.ps1
$here = Split-Path -Parent $MyInvocation.MyCommand.Path
$team = Join-Path $here '..\src\main\java\org\firstinspires\ftc\teamcode'
$tmp  = Join-Path $env:TEMP 'ftc-odosim'
Remove-Item -Recurse -Force $tmp -ErrorAction SilentlyContinue
New-Item -ItemType Directory -Force "$tmp\src" | Out-Null
foreach ($f in 'Localizer','Pose','RobotConstants','AutoBase','RedAuto','BlueAuto','Alliance','PoseStorage') { Copy-Item "$team\$f.java" "$tmp\src\" }
Copy-Item "$here\sim\*.java" "$tmp\src\"
$files = @(Get-ChildItem -Recurse "$here\stub" -Filter *.java | ForEach-Object FullName) + @(Get-ChildItem "$tmp\src\*.java" | ForEach-Object FullName)
javac -nowarn -d "$tmp\out" $files
if ($LASTEXITCODE -eq 0) { java -cp "$tmp\out" org.firstinspires.ftc.teamcode.Sim (Join-Path $here 'autos.csv') }
