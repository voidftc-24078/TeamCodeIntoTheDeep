package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.command.SubsystemBase;
import com.arcrobotics.ftclib.util.Timing;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.states.ClawState;
import org.firstinspires.ftc.teamcode.states.WristState;
import org.firstinspires.ftc.teamcode.tuning.ArmTuning;

import java.util.concurrent.TimeUnit;

@Config
public class Grip extends SubsystemBase {

    public static double clawOpenPosition=0.2;
    public static double clawClosePosition=0.0;
    public static double wristDownPosition=0.7;
    public static double wristUpPosition=0.6;
    public static double wristDrivePosition=0.5;
    // seconds
    public static long wristSpeed=1000;
    // ms
    public static long clawSpeed=200;
    
    Servo clawServo;
    Servo wristServo;
    Telemetry telemetry;
    Arm arm;
    public Grip(Servo ClawServo, Servo WristServo, Telemetry Telemetry, Arm Arm) {
        clawServo=ClawServo;
        wristServo=WristServo;
        telemetry=Telemetry;
        arm=Arm;
    }

    ClawState clawState = null;
    WristState wristState = null;
    Timing.Timer clawTimer = new Timing.Timer(clawSpeed, TimeUnit.MILLISECONDS);
    Timing.Timer wristTimer = new Timing.Timer(wristSpeed, TimeUnit.MILLISECONDS);
    public void init(){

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
                if (arm.pivotSetpoint<= ArmTuning.pivotHorizontalPosition) {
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
        wristTimer.start();
        wristServo.setPosition(position);
    }

    public void adjustWrist(double change){
        moveWrist(wristServo.getPosition()+change);
    }
    public boolean hasClawFinished(){
        return clawTimer.done();
    }
    public boolean hasWristFinished(){
        return wristTimer.done();
    }
    @Override
    public void periodic() {
        telemetry.addData("claw state",clawState);
        telemetry.addData("wrist state", wristState);
    }
}
