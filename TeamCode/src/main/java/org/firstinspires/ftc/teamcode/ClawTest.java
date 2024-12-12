package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name="ClawTest")
public class ClawTest extends BaseAuto {
    @Override
    public void runOpMode() {
        super.runOpMode();
        robot.arm.wrist.setPosition(0.5);
        waitWrist(0.5);
        openClaw();
        robot.arm.wrist.setPosition(0);
        waitWrist(0);
        closeClaw();
        robot.arm.wrist.setPosition(1);
        waitWrist(1);
    }
}
