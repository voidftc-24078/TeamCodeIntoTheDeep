package org.firstinspires.ftc.teamcode.subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Jeffery;
//import com.qualcomm.robotcore.util.Range;

//import org.firstinspires.ftc.robotcore.external.Telemetry;
public class Drivetrain extends SubsystemBase {
    public DcMotorEx fl;
    public DcMotorEx fr;
    public DcMotorEx bl;
    public DcMotorEx br;

    private Double encoderResolution;
    private Telemetry.Item telemetry = null;

    private Imu imu;

    public Drivetrain(
            DcMotorEx Fl,
            DcMotorEx Fr,
            DcMotorEx Bl,
            DcMotorEx Br,
            Double EncoderResolution,
            Telemetry.Item Telemetry,
            Imu Imu
    ) {
        fl=Fl;
        fr=Fr;
        bl=Bl;
        br=Br;
        encoderResolution=EncoderResolution;
        telemetry=Telemetry;
        imu=Imu;
    }

    private static final double VELOCITY_MULTIPLIER = 2400;

    public void init() {

        //fl.setVelocityPIDFCoefficients(10, 3, 0, 15);
        //fr.setVelocityPIDFCoefficients(10, 3, 0, 15);
        //bl.setVelocityPIDFCoefficients(10, 3, 0, 15);
        //br.setVelocityPIDFCoefficients(10, 3, 0, 15);

        //fl.setPositionPIDFCoefficients(10);
        //fr.setPositionPIDFCoefficients(10);
        //bl.setPositionPIDFCoefficients(10);
        //br.setPositionPIDFCoefficients(10);

    }
    public void drive(double forward, double turn, double side) {
        telemetry.setValue("%.2f %.2f %.2f", forward, turn, side);
        double frontLeftPower  = forward + side + turn;
        double frontRightPower = forward - side - turn;
        double backLeftPower   = forward - side + turn;
        double backRightPower  = forward + side - turn;

        double max = Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower));
        max = Math.max(max, Math.abs(backLeftPower));
        max = Math.max(max, Math.abs(backRightPower));

        if (max > 1.0) {
            frontLeftPower  /= max;
            frontRightPower /= max;
            backLeftPower   /= max;
            backRightPower  /= max;
        }

        setDriveVelocity(frontLeftPower*VELOCITY_MULTIPLIER ,
                frontRightPower *VELOCITY_MULTIPLIER,
                backLeftPower *VELOCITY_MULTIPLIER,
                backRightPower *VELOCITY_MULTIPLIER);
    }

    public void setDriveVelocity(double frontLeftVelocity, double frontRightVelocity, double backLeftVelocity,
                                 double backRightVelocity) {
        telemetry.setValue("%.2f %.2f %.2f %.2f", frontLeftVelocity, frontRightVelocity, backLeftVelocity, backRightVelocity);
        fl.setPower(frontLeftVelocity);
        fr.setPower(frontRightVelocity);
        bl.setPower(backLeftVelocity);
        br.setPower(backRightVelocity);
    }

    public void enableEncoders() {
        fl.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        fr.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        bl.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        br.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    public void disableEncoders() {
        fl.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        fr.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        bl.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        br.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void autoStopTheMotors() {

        // Stop all motion;
        fl.setVelocity(0);
        fr.setVelocity(0);
        bl.setVelocity(0);
        br.setVelocity(0);

        // Turn off RUN_TO_POSITION
        fl.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        fr.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        bl.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        br.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }


    static final double     COUNTS_PER_MOTOR_REV    = 537.7 ;    // eg: 5203 GoBilda Motor
    static final double     DRIVE_GEAR_REDUCTION    = 1.0 ;     // No External Gearing.
    static final double     WHEEL_DIAMETER_INCHES   = 3.779527559 ;     // For figuring circumference
    static final double     COUNTS_PER_INCH         = (COUNTS_PER_MOTOR_REV * DRIVE_GEAR_REDUCTION) /
            (WHEEL_DIAMETER_INCHES * 3.1415);

    public void encoderSet(double speed,
                           double frontLeftInches, double frontRightInches, double backLeftInches, double backRightInches) {
        int newFrontLeftTarget;
        int newFrontRightTarget;
        int newBackLeftTarget;
        int newBackRightTarget;

        // Determine new target position, and pass to motor controller
        newFrontLeftTarget = fl.getCurrentPosition() + (int)(frontLeftInches * COUNTS_PER_INCH);
        newFrontRightTarget = fr.getCurrentPosition() + (int)(frontRightInches * COUNTS_PER_INCH);
        newBackLeftTarget = bl.getCurrentPosition() + (int)(backLeftInches * COUNTS_PER_INCH);
        newBackRightTarget = br.getCurrentPosition() + (int)(backRightInches * COUNTS_PER_INCH);
        fl.setTargetPosition(newFrontLeftTarget);
        fr.setTargetPosition(newFrontRightTarget);
        bl.setTargetPosition(newBackLeftTarget);
        br.setTargetPosition(newBackRightTarget);
        // Turn On RUN_TO_POSITION
        fl.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        fr.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        bl.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        br.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        fl.setVelocity(Math.abs(speed));
        fr.setVelocity(Math.abs(speed));
        bl.setVelocity(Math.abs(speed));
        br.setVelocity(Math.abs(speed));
    }

    public boolean areTheMotorsBusy() {
        return fl.isBusy() || fr.isBusy() || bl.isBusy() || br.isBusy();
    }

    // Returns FALSE to END. Returns TRUE to CONTINUE.
    public boolean autoTurnToHeading(double wanted) {
        double heading = Math.toDegrees(imu.getHeading());
        double error = wanted - heading;
        if (error < -180) {
            error = error + 360;
        } else if (error > 180) {
            error = error - 360;
        }
        double velocity = error * 40 + 80 * Math.signum(error); // P control-ish
        velocity = Range.clip(velocity, -1600, 1600);
        fl.setVelocity(-velocity);
        fr.setVelocity(velocity);
        bl.setVelocity(-velocity);
        br.setVelocity(velocity);
        if (Math.abs(error) < 0.5) {
            fl.setVelocity(0);
            fr.setVelocity(0);
            bl.setVelocity(0);
            br.setVelocity(0);
            return false;
        }
        telemetry.setValue("%.2f %.2f %.2f %.2f", velocity, error, heading, fl.getVelocity());
        return true;
    }
}
