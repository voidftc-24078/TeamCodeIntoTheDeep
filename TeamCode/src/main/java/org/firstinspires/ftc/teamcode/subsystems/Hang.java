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

    public double leftOffset;
    public double rightOffset;

    public double leftPower = 0.0;
    public double rightPower = 0.0 ;
    public double targetPower = 0.0 ;

    public boolean isEnabled = false;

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

    public void setPower(double power){
        targetPower = power;
    }
    public void setLift(double power){
        leftLift.setPower(power);
        rightLift.setPower(power);
    }
    @Override
    public void periodic() {
        double leftTicks = leftLift.getCurrentPosition()-leftOffset;
        double rightTicks = rightLift.getCurrentPosition()-rightOffset;

        double leftPosition = (leftTicks/751.8)*0.295276;
        double rightPosition = (rightTicks/751.8)*0.295276;

    if((leftPosition<= downPosition && rightPosition<=downPosition)&& targetPower>=0){
        setLift(targetPower);
    }
    else if ((leftPosition>=upPosition && rightPosition>=upPosition) && targetPower<=0){
        setLift(targetPower);
    }
    else if ((leftPosition>downPosition && rightPosition>downPosition)&& (leftPosition<upPosition&&rightPosition<upPosition)) {
        setLift(targetPower);
    }


//        if ((leftPosition <= upPosition) && leftPosition >= downPosition)
//                &&(rightPosition <= upPosition && rightPosition >= downPosition)) {
//            leftLift.setPower(leftPower);
//            rightLift.setPower(rightPower);
//        } else {
//            telemetry.addLine("can't move lift any further :P");
//        }
//

        telemetry.addData("left hang ticks", leftTicks);
        telemetry.addData("right hang ticks", rightTicks);
        telemetry.addData("left hang position", leftPosition);
        telemetry.addData("right hang position", rightPosition);
        telemetry.addData("hang isEnabled", isEnabled);
        telemetry.addData("left hang power",leftPower);
        telemetry.addData("right hang power",rightPower);
        telemetry.addData("hang target power", targetPower);
    }
}
