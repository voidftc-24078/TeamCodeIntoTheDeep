package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.command.SubsystemBase;
import com.arcrobotics.ftclib.controller.PIDController;
import com.arcrobotics.ftclib.util.Timing;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.states.ClawState;
import org.firstinspires.ftc.teamcode.states.WristState;
import org.firstinspires.ftc.teamcode.util.AbsoluteAnalogEncoder;

import java.util.concurrent.TimeUnit;

@Config
public class Grip extends SubsystemBase {

    public static double clawOpenPosition=0.2;
    public static double clawClosePosition=0.0;
    public static double wristDownPosition=0.8;
    public static double wristUpPosition=0.632;
    public static double wristDrivePosition=0.7;
    // seconds
    public static long wristSpeed=1000;
    // ms
    public static long clawSpeed=200;

    public static double wristTolerance = 0.1;

    public double wristSetPoint = 0.0;

    @Config
    public static class WristPidCoefficients {
        public static double p = 0.0;
        public static double i = 0.0;
        public static double d = 0.0;
    }

    public PIDController wristPid = new PIDController(WristPidCoefficients.p,WristPidCoefficients.i,WristPidCoefficients.d);
    
    Servo clawServo;
    CRServo wristCRServo;
    Telemetry telemetry;
    Arm arm;

    AbsoluteAnalogEncoder wristEncoder;
    public Grip(Servo clawServo, CRServo wristCRServo, Telemetry telemetry, Arm arm, AbsoluteAnalogEncoder wristEncoder) {
        this.clawServo=clawServo;
        this.wristCRServo=wristCRServo;
        this.telemetry=telemetry;
        this.arm=arm;
        this.wristEncoder=wristEncoder;
    }

    ClawState clawState;
    WristState wristState;
    Timing.Timer clawTimer = new Timing.Timer(clawSpeed, TimeUnit.MILLISECONDS);
    Timing.Timer wristTimer = new Timing.Timer(wristSpeed, TimeUnit.MILLISECONDS);

    public void init(){
        wristCRServo.setPower(0);
        wristPid.reset();
    }

    public void setClaw(ClawState state){
        if(clawState==state) {
            return;
        }
        clawState=state;
        switch (state) {
            case OPEN:
                moveClaw(clawOpenPosition);
                break;
            case CLOSED:
                moveClaw(clawClosePosition);
                break;
        }
    }

    public void setWrist(WristState state){
        if(wristState==state) {
            return;
        }
        switch (state) {
            case UP:
                if (arm.pivotSetpoint<=Arm.pivotMiddlePosition) {
                    return;
                }
                moveWrist(wristUpPosition);
                break;
            case DOWN:
                moveWrist(wristDownPosition);
                break;
            case DRIVE:
                moveWrist(wristDrivePosition);
                break;
        }
        wristState=state;
    }

    public void toggleClaw() {
        if(clawState==ClawState.CLOSED) {
            setClaw(ClawState.OPEN);
        } else {
            setClaw(ClawState.CLOSED);
        }
    }

    public void moveClaw(double position) {
        clawTimer.start();
        clawServo.setPosition(position);
    }

    public void moveWrist(double position) {
        //wristTimer.start();
        wristSetPoint=position;
//        wristCRServo.setPosition(position);
    }

    public void adjustWrist(double change){
        wristSetPoint+=change;
        //moveWrist(wristCRServo.getPosition()+change);

    }
    public boolean hasClawFinished(){
        return clawTimer.done();
    }
    public boolean hasWristFinished(){
        return Math.abs(wristPid.getPositionError()) <= wristTolerance;
    //    return wristTimer.done();
    }

    @Override
    public void periodic() {
        wristCRServo.setPower(wristPid.calculate(wristEncoder.getPosition(),wristSetPoint));

        telemetry.addData("claw state",clawState);
        telemetry.addData("wrist state", wristState);
    }
}
