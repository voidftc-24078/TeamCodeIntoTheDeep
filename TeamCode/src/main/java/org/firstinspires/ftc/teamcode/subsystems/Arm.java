package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.command.SubsystemBase;
import com.arcrobotics.ftclib.controller.PIDController;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Jeffery;

public class Arm extends SubsystemBase {
    public static double CLAW_OPEN_POSITION=0.55;
    public static double CLAW_CLOSE_POSITION=0.54;
    // create arm object and initialize it.
    public DcMotorEx slide;
    public DcMotorEx pivot;
    public Servo wrist;
    public Servo claw;

    private Double encoderResolution;
    public Arm (
            DcMotorEx Slide,
            DcMotorEx Pivot,
            Servo Wrist,
            Servo Claw,
            Double EncoderResolution
    ) {
        slide=Slide;
        pivot=Pivot;
        wrist=Wrist;
        claw=Claw;
        encoderResolution=EncoderResolution;
    }

    @Config
    public static class PIDCoeff {
        public static double p = 0.0;
        public static double i = 0.0;
        public static double d = 0.0;
    }

    PIDController pid = new PIDController(PIDCoeff.p,PIDCoeff.i,PIDCoeff.d);

    public void init() {
        slide.setPower(0);
        pivot.setPower(0);
        
    }

    public void autoStopTheMotors() {

        // Stop all motion;
        slide.setVelocity(0);
        pivot.setVelocity(0);

        // Turn off RUN_TO_POSITION
        slide.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        pivot.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    public void moveSlide(double distance,double power) {
        slide.setTargetPosition((int) (distance * encoderResolution));
        slide.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        //robot.arm.slide.setPower(power);

    }
    public void movePivot(double distance,double power) {
        pivot.setTargetPosition((int) (distance * encoderResolution));

        pivot.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        pivot.setPower(power);

    }
    public void waitPivot() {
        while(pivot.isBusy());
    }
    public void waitSlide() {
        while(slide.isBusy());
    }
    public void closeClaw() {
        claw.setPosition(CLAW_CLOSE_POSITION);
    }
    public void openClaw() {
        claw.setPosition(CLAW_OPEN_POSITION);
    }
}
