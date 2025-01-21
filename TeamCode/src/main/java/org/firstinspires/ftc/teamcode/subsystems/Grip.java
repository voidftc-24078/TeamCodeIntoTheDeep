package org.firstinspires.ftc.teamcode.subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.arcrobotics.ftclib.util.Timing;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.states.ClawState;
import org.firstinspires.ftc.teamcode.states.WristState;
import org.firstinspires.ftc.teamcode.tuning.GripTuning;

import java.util.concurrent.TimeUnit;

public class Grip extends SubsystemBase {
    Servo clawServo;
    Servo wristServo;
    Telemetry telemetry;
    public Grip(Servo ClawServo, Servo WristServo, Telemetry Telemetry) {
        clawServo=ClawServo;
        wristServo=WristServo;
        telemetry=Telemetry;
    }

    ClawState clawState;
    WristState wristState;
    Timing.Timer clawTimer = new Timing.Timer(GripTuning.clawSpeed, TimeUnit.MILLISECONDS);
    Timing.Timer wristTimer = new Timing.Timer(GripTuning.wristSpeed);
    public void init(){

    }

    public void setClaw(ClawState state){
        if(clawState==state) {
            return;
        }
        clawState=state;
        switch (state) {
            case OPEN:
                moveClaw(GripTuning.clawOpenPosition);
                break;
            case CLOSED:
                moveClaw(GripTuning.clawClosePosition);
                break;
        }
    }

    public void setWrist(WristState state){
        if(wristState==state) {
            return;
        }
        wristState=state;
        switch (state) {
            case UP:
                moveWrist(GripTuning.wristUpPosition);
                break;
            case DOWN:
                moveWrist(GripTuning.wristDownPosition);
                break;
        }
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
