package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name="ClawTest")
public class ClawTest extends BaseAuto {
    @Override
    public void runOpMode(){
        super.runOpMode();
        openClaw();
        sleep(1000);
        closeClaw();
    }
}
