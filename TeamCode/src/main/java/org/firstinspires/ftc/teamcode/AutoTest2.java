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
        super.robot.autonomous=true;
        encoderDrive(1000,-24,-24,-24,-24,4);
        movePivot(0.4,0.5);
        while(robot.arm.pivot.isBusy()){};
        moveSlide(3,1);
        while(robot.arm.slide.isBusy()){};
        movePivot(0.3,0.3);
        encoderDrive(0300,2,2,2,2,1);
        sleep(2000);
        moveSlide(0,1);
        movePivot(0,0.3);
        sleep(2000);
        //super.robot.arm.slide.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        //super.robot.arm.pivot.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        //super.robot.arm.pivot.setPower(0.8);
        encoderDrive(1000,47,-47,-47,47,4);
    }
}
