package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Arm {
    // create arm object and initialize it.
    public DcMotorEx slide = null;
    public DcMotorEx pivot = null;
    public Servo wrist = null;
    public Servo claw = null;

    private Hardware hardware;
    private Telemetry.Item armTelemetry = null;
    
    public Arm(Hardware hw) { hardware = hw; }

    public void init() {
        slide = hardware.hwMap.get(DcMotorEx.class, "slide");
        pivot = hardware.hwMap.get(DcMotorEx.class, "pivot");
        wrist = hardware.hwMap.get(Servo.class, "wrist");
        claw = hardware.hwMap.get(Servo.class, "claw");
        
        slide.setDirection(DcMotor.Direction.REVERSE);
        pivot.setDirection(DcMotor.Direction.FORWARD);
        
        // default  the runmode to RUN_USING_ENCODER for now, Hardware can define otherwise
        slide.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        pivot.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        
        slide.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        pivot.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        slide.setPower(0);
        pivot.setPower(0);


        slide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        pivot.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        
    }

    public void autoStopTheMotors() {

        // Stop all motion;
        slide.setVelocity(0);
        pivot.setVelocity(0);

        // Turn off RUN_TO_POSITION
        slide.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        pivot.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }
}
