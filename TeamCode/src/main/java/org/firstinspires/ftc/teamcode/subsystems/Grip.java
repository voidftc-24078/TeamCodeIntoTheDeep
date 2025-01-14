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

    public void init(){

    }

    public void setClaw(ClawState state){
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
        switch (state) {
            case UP:
                wristServo.setPosition(GripTuning.wristUpPosition);
                break;
            case DEPOSIT:
                wristServo.setPosition(GripTuning.wristDepositPosition);
                break;
            case INTAKE:
                wristServo.setPosition(GripTuning.wristIntakePosition);
                break;
        }
    }

    public void toggleClaw() {
        if(clawServo.getPosition()==GripTuning.clawClosePosition) {
            clawServo.setPosition(GripTuning.clawOpenPosition);
        } else {
            clawServo.setPosition(GripTuning.clawClosePosition);
        }
    }

    public void moveClaw(double position) {
        clawServo.setPosition(position);
    }

    public void moveWrist(double position) {
        wristServo.setPosition(position);
    }

    public void adjustWrist(double change){
        wristServo.setPosition(wristServo.getPosition()+change);
    }

    public void adjustClaw(double change){
        clawServo.setPosition(clawServo.getPosition()+change);
    }
}
