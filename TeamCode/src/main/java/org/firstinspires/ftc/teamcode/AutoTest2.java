package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@Autonomous(name="AutoTest2")
public class AutoTest2 extends BaseAuto {
    @Override
    public void runOpMode() {
        // initialize robot
        super.runOpMode();
        robot.autonomous=true;
        debug("driving forward");
        encoderDrive(1000,-24,-24,-24,-24,4);
        debug("moving pivot");
        movePivot(0.4,0.5);
        waitPivot();
        debug("moving slide");
        moveSlide(3,1);
        debug("waiting for slide");
        waitSlide();
        sleep(3000);
        debug("moving slide back");
        moveSlide(0.4,1);
        debug("waiting for slide");
        waitSlide();
        debug("moving pivot");
        movePivot(0,0.3);
        debug("waiting for pivot");
        waitPivot();
        debug("strafing");
        //robot.arm.slide.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        //robot.arm.pivot.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        //robot.arm.pivot.setPower(0.8);
        encoderDrive(1000,47,-47,-47,47,4);
    }
}
