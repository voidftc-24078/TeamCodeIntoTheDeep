package org.firstinspires.ftc.teamcode.subsystems;

import static java.lang.Math.PI;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.command.SubsystemBase;
import com.arcrobotics.ftclib.command.WaitUntilCommand;
import com.arcrobotics.ftclib.controller.PIDController;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.TouchSensor;

import org.firstinspires.ftc.teamcode.states.PivotState;
import org.firstinspires.ftc.teamcode.states.SlideState;
import org.firstinspires.ftc.robotcore.external.Telemetry;

@Config
public class Arm extends SubsystemBase {
    public static double pivotDownPosition = 0.0;
    public static double pivotUpPosition = 115.0;
    public static double slideOutPosition = 19.8;
    public static double slideInPosition = 0.0;

    public static double slideHighBasketPosition = slideOutPosition;
    public static double slideLowBasketPosition = 0.0;
    public static double slideHighChamberPosition = 0.0;
    public static double slideLowChamberPosition = 0.0;
    public static double slideSubmersiblePosition = 0.0;
    public static double slideSlightlyOutPosition = 2.5;
    public static double slideSubmersibleMaxPosition = 17.8;
    public static double pivotDepositBackPosition = pivotUpPosition - 8.0;
    public static double pivotDepositFrontPosition = 88.6;
    public static double pivotMiddlePosition = 90.0;
    public static double pivotHorizontalPosition = 20.0;
    public static double pivotHighChamberPosition = 48.0;

    public static double pivotTolerance = 1.0;
    public static double slideTolerance = 2.0;

    // create arm object and initialize it.
    public DcMotorEx slide;
    public DcMotorEx pivot;
    public Servo wrist;
    public Servo claw;
    private Telemetry telemetry;
    public TouchSensor endStop;

    public double pivotOffset = 0.0;
    public boolean isEnabled = true;

    public boolean slideIsFinished = true;
    public boolean pivotIsFinished = true;

    public double slidePosition;
    public double pivotPosition;

    double spoolDiameter = 1.50394; // 3421-0014-0060 diameter [in]
    public Arm (
            DcMotorEx slide,
            DcMotorEx pivot,
            Telemetry telemetry,
            TouchSensor endStop
    ) {
        this.slide=slide;
        this.pivot=pivot;
        this.telemetry=telemetry;
        this.endStop=endStop;
    }

    @Config
    public static class SlidePidCoefficients {
        public static double p = 0.8;
        public static double i = 0.0;
        public static double d = 0.0;
    }

    @Config
    public static class PivotPidCoefficients {
        public static double p = 0.08;
        public static double i = 0.0;
        public static double d = 0.0;
    }

    public PIDController slidePid = new PIDController(SlidePidCoefficients.p, SlidePidCoefficients.i, SlidePidCoefficients.d);
    public PIDController pivotPid = new PIDController(PivotPidCoefficients.p, PivotPidCoefficients.i, PivotPidCoefficients.d);

    public double pivotSetpoint = 0.0;
    public double slideSetpoint = 0.0;

    public SequentialCommandGroup resetArm = new SequentialCommandGroup(
            new InstantCommand(() -> {
                isEnabled = false;
                pivot.setPower(-1);
            }),
            new WaitUntilCommand(()-> endStop.isPressed()),
            new InstantCommand(() -> {
                pivotOffset = pivot.getCurrentPosition();
                pivot.setPower(0);
                isEnabled = true;
            })
    );

    public void init() {
        slide.setPower(0);
        pivot.setPower(0);
        slidePid.reset();
        pivotPid.reset();
        slide.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        pivot.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }


    public void setPivot(PivotState state) {
        switch (state) {
            case DOWN:
                pivotSetpoint = pivotDownPosition;
                break;
            case DEPOSITBACK:
                pivotSetpoint = pivotDepositBackPosition;
                break;
            case DEPOSITFRONT:
                pivotSetpoint = pivotDepositFrontPosition;
                break;
            case MIDDLE:
                pivotSetpoint = pivotMiddlePosition;
                break;
            case HORIZONTAL:
                pivotSetpoint = pivotHorizontalPosition;
                break;
            case HIGHCHAMBER:
                pivotSetpoint = pivotHighChamberPosition;
                break;
            case UP:
                pivotSetpoint = pivotUpPosition;
        }
    }

    public void setSlide(SlideState state) {
        switch (state) {
            case IN:
                slideSetpoint = slideInPosition;
                break;
            case LOWBASKET:
                slideSetpoint = slideLowBasketPosition;
                break;
            case HIGHBASKET:
                slideSetpoint = slideHighBasketPosition;
                break;
            case LOWCHAMBER:
                slideSetpoint = slideLowChamberPosition;
                break;
            case HIGHCHAMBER:
                slideSetpoint = slideHighChamberPosition;
                break;
            case SUBMERSIBLE:
                slideSetpoint = slideSubmersiblePosition;
                break;
            case SLIGHTLYOUT:
                slideSetpoint = slideSlightlyOutPosition;
                break;
        }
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
       if (pivotSetpoint+change <= pivotUpPosition && pivotSetpoint+change >= pivotDownPosition){
           pivotSetpoint+=change;
       } else {
           telemetry.addLine("can't move pivot any further :P");
       }
    }

    public void adjustSlide(double change) {
       if (slideSetpoint+change <= slideOutPosition && slideSetpoint+change >= slideInPosition){
           if (pivotSetpoint <= pivotMiddlePosition && slideSetpoint+change >= slideSubmersibleMaxPosition) {
               return;
           }
           slideSetpoint+=change;
       } else {
           telemetry.addLine("can't move slide any further :P");
       }
    }
    
    @Override
    public void periodic() {
        double slideTicks = -slide.getCurrentPosition();
        // unwrap the spool to get extension position to compare to
        // circumference of a circle is pi*diameter
        slidePosition = (slideTicks/1425.1)*spoolDiameter*PI; // [inches]
        slide.setPower(slidePid.calculate(slidePosition,slideSetpoint));
        double pivotTicks = pivot.getCurrentPosition() - pivotOffset;
        // get pivot position in degrees; also multiplying by 5 because 100:20 (5:1) ratio on the pivot gearbox.
        pivotPosition = ((pivotTicks/2786.2)/5.0)*360.0; // [degrees]

        if(isEnabled) {
            pivot.setPower(pivotPid.calculate(pivotPosition, pivotSetpoint));
        }

        pivotIsFinished = Math.abs(pivotPid.getPositionError()) <= pivotTolerance;
        slideIsFinished = Math.abs(slidePid.getPositionError()) <= slideTolerance;

        telemetry.addData("pivot setpoint", pivotSetpoint);
        telemetry.addData("slide setpoint", slideSetpoint);
        telemetry.addData("slide ticks", slideTicks);
        telemetry.addData("slide position", slidePosition);
        telemetry.addData("pivot ticks", pivotTicks);
        telemetry.addData("pivot position", pivotPosition);
        telemetry.addData("pivotIsFinished", pivotIsFinished);
        telemetry.addData("slideIsFinished", slideIsFinished);
        telemetry.addData("pivot offset", pivotOffset);
    }
    public void loop() {
        periodic();
    }
}
