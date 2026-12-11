package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Blue Auto", group = "Auto", preselectTeleOp = "Main TeleOp")
public class BlueAuto extends AutoBase {
    @Override
    protected Alliance alliance() {
        return Alliance.BLUE;
    }
}
