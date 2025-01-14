package org.firstinspires.ftc.teamcode.subsystems;

import static java.lang.Math.PI;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.command.SubsystemBase;
import com.arcrobotics.ftclib.controller.PIDController;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.tuning.ArmTuning;
import org.firstinspires.ftc.teamcode.tuning.ArmTuning.*;
import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Arm extends SubsystemBase {

    // create arm object and initialize it.
    public DcMotorEx slide;
    public DcMotorEx pivot;
    public Servo wrist;
    public Servo claw;
    private Telemetry telemetry;

    double spoolDiameter = 1.50394; // 3421-0014-0060 diameter [in]
    public Arm (
            DcMotorEx Slide,
            DcMotorEx Pivot,
            Telemetry Telemetry
    ) {
        slide=Slide;
        pivot=Pivot;
        telemetry=Telemetry;
    }

    // TODO: tune
    @Config
    public static class SlideTuning {
        public static double p = 0.8;
        public static double i = 0.0;
        public static double d = 0.0;
    }

    @Config
    public static class PivotTuning {
        public static double p = 0.08;
        public static double i = 0.0;
        public static double d = 0.0;
    }

    public PIDController slidePid = new PIDController(SlideTuning.p, SlideTuning.i, SlideTuning.d);
    public PIDController pivotPid = new PIDController(PivotTuning.p, PivotTuning.i, PivotTuning.d);

    public double pivotSetpoint = 0.0;
    public double slideSetpoint = 0.0;

    public void init() {
        slide.setPower(0);
        pivot.setPower(0);
        slidePid.reset();
        pivotPid.reset();
        slide.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        pivot.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void autoStopTheMotors() {
        // Stop all motion;
        slide.setVelocity(0);
        pivot.setVelocity(0);
    }

    /**
     * Moves the slide; setting the pid controller target
     *
     * @param position Slide position in inches
     */
    public void moveSlide(double position) {
        slideSetpoint = position;
    }

    /**
     * Moves the pivot; setting the pid controller target
     *
     * @param degrees Amount to move in degrees
     */
    public void movePivot(double degrees) {
      pivotSetpoint = degrees;
    }

    public void adjustPivot(double change) {
       if (pivotSetpoint+change <= ArmTuning.pivotUpPosition && pivotSetpoint+change >= ArmTuning.pivotDownPosition){
           pivotSetpoint+=change;
       } else {
           telemetry.addLine("can't move pivot any further :P");
       }
    }

    public void adjustSlide(double change) {
       if (slideSetpoint+change <= ArmTuning.slideOutPosition && slideSetpoint+change >= ArmTuning.slideInPosition){
           slideSetpoint+=change;
       } else {
           telemetry.addLine("can't move slide any further :P");
       }
    }
    
    @Override
    public void periodic() {
        double slideTicks = slide.getCurrentPosition();
        // unwrap the spool to get extension position to compare to
        // circumference of a circle is pi*diameter
        double slidePosition = (slideTicks/1425.1)*spoolDiameter*PI; // [inches]
        slide.setPower(slidePid.calculate(slidePosition,slideSetpoint));
        double pivotTicks = pivot.getCurrentPosition();
        // get pivot position in degrees; also multiplying by 5 because 100:20 (5:1) ratio on the pivot gearbox.
        double pivotPosition = ((pivotTicks/2786.2)/5.0)*360.0; // [degrees]
        pivot.setPower(pivotPid.calculate(pivotPosition,pivotSetpoint));
        telemetry.addData("pivot setpoint", pivotSetpoint);
        telemetry.addData("slide setpoint", slideSetpoint);
        telemetry.addData("slide ticks", slideTicks);
        telemetry.addData("slide position", slidePosition);
        telemetry.addData("pivot ticks", pivotTicks);
        telemetry.addData("pivot position", pivotPosition);
    }
}
