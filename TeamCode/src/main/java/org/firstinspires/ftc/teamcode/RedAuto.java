package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Red Auto", group = "Auto", preselectTeleOp = "Main TeleOp")
public class RedAuto extends AutoBase {
    @Override
    protected Alliance alliance() {
        return Alliance.RED;
    }
}
