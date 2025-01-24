package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.command.SubsystemBase;
import com.arcrobotics.ftclib.controller.PIDController;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.states.LiftState;

@Config
public class Hang extends SubsystemBase {
    public static double upPosition = 0.0;
    public static double downPosition = 0.0;
    public static double tolerance = 0.1;

    public double leftOffset;
    public double rightOffset;

    public double leftPower = 0.0;
    public double rightPower = 0.0 ;

    @Config
    public static class LeftHangPid {
        public static double p = 0.0;
        public static double i = 0.0;
        public static double d = 0.0;
    }

    @Config
    public static class RightHangPid {
        public static double p = 0.0;
        public static double i = 0.0;
        public static double d = 0.0;
    }

    public static PIDController leftPid = new PIDController(LeftHangPid.p,LeftHangPid.i,LeftHangPid.d);
    public static PIDController rightPid = new PIDController(RightHangPid.p,RightHangPid.i,RightHangPid.d);

    public boolean isEnabled = false;
    public boolean isFinished = true;

    public DcMotorEx leftLift;
    public DcMotorEx rightLift;
    public Telemetry telemetry;

    public double setPoint = 0.0;

    public Hang(
            DcMotorEx LeftLift,
            DcMotorEx RightLift,
            Telemetry Telemetry
    ) {
        leftLift=LeftLift;
        rightLift=RightLift;
        telemetry=Telemetry;
    }

    public void init() {
        leftLift.setPower(0);
        rightLift.setPower(0);
//        leftPid.reset();
//        rightPid.reset();
        leftLift.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightLift.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        leftOffset=leftLift.getCurrentPosition();
        rightOffset=rightLift.getCurrentPosition();
    }

    public void set(LiftState state) {
        switch (state) {
            case UP:
                move(upPosition);
                break;
            case DOWN:
                move(downPosition);
                break;
        }
    }

    public void move(double position) {
        setPoint = position;
    }

    public void adjust(double change) {
        if (setPoint+change <= upPosition && setPoint+change >= downPosition){
            move(setPoint+change);
        } else {
            telemetry.addLine("can't move lift any further :P");
        }
    }

    @Override
    public void periodic() {
        double leftTicks = leftLift.getCurrentPosition()-leftOffset;
        double rightTicks = rightLift.getCurrentPosition()-rightOffset;

        double leftPosition = (leftTicks/751.8)*0.295276;
        double rightPosition = (rightTicks/751.8)*0.295276;

        if(isEnabled==true) {
            leftPower = leftPid.calculate(leftPosition);
            rightPower = rightPid.calculate(rightPosition);
        }

//        if ((leftPosition <= upPosition) && leftPosition >= downPosition)
//                &&(rightPosition <= upPosition && rightPosition >= downPosition)) {
//            leftLift.setPower(leftPower);
//            rightLift.setPower(rightPower);
//        } else {
//            telemetry.addLine("can't move lift any further :P");
//        }
//
        isFinished = (Math.abs(leftPid.getPositionError())<=tolerance) && (Math.abs(rightPid.getPositionError())<=tolerance);

        telemetry.addData("hang setpoint", setPoint);
        telemetry.addData("left hang ticks", leftTicks);
        telemetry.addData("right hang ticks", rightTicks);
        telemetry.addData("left hang position", leftPosition);
        telemetry.addData("right hang position", rightPosition);
        telemetry.addData("hang isEnabled", isEnabled);
        telemetry.addData("hang isFinished", isFinished);
        telemetry.addData("left hang power",leftPower);
        telemetry.addData("right hang power",rightPower);
    }
}
