package org.firstinspires.ftc.teamcode.subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.states.ClawState;
import org.firstinspires.ftc.teamcode.states.WristState;
import org.firstinspires.ftc.teamcode.tuning.GripTuning;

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

    double elapsedTime;

    double estimatedTime;

    double lastClawPosition;

    long startTime;

    public void init(){

    }

    public void setClaw(ClawState state){
        clawState=state;
        switch (state) {
            case OPEN:
                clawServo.setPosition(GripTuning.clawOpenPosition);
                break;
            case CLOSED:
                clawServo.setPosition(GripTuning.clawClosePosition);
                break;
        }
    }

    public void setWrist(WristState state){
        wristState=state;
        switch (state) {
            case UP:
                wristServo.setPosition(GripTuning.wristUpPosition);
                break;
            case DOWN:
                wristServo.setPosition(GripTuning.wristDownPosition);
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
        lastClawPosition = clawServo.getPosition();
        startTime = System.currentTimeMillis();
        clawServo.setPosition(position);
    }

    public void moveWrist(double position) {
        wristServo.setPosition(position);
    }

    public boolean hasClawFinished() {
        elapsedTime = System.currentTimeMillis() - startTime;
        estimatedTime = Math.abs(lastClawPosition - clawServo.getPosition())*GripTuning.estimatedServoSpeed;
        return elapsedTime >= estimatedTime;
    }

    public void adjustWrist(double change){
        wristServo.setPosition(wristServo.getPosition()+change);
    }

    public void adjustClaw(double change){
        clawServo.setPosition(clawServo.getPosition()+change);
    }

    @Override
    public void periodic() {
        telemetry.addData("claw state",clawState);
        telemetry.addData("wrist state", wristState);

        telemetry.addData("claw elapsed time",elapsedTime);
        telemetry.addData("claw estimated time", estimatedTime);
        telemetry.addData("last claw position", lastClawPosition);
        telemetry.addData("current claw position", clawServo.getPosition());
    }
}
