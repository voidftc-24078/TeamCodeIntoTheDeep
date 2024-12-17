package org.firstinspires.ftc.teamcode;

import android.annotation.SuppressLint;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

//import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.JavaUtil;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.hardware.Hardware;

@Disabled
@TeleOp(name="DO NOT USE!!! TELEOP BASE LIBRARY !!!!")
public class BaseTeleOp extends LinearOpMode {
    public static double CLAW_OPEN_POSITION=0.55;
    public static double CLAW_CLOSE_POSITION=0.54;
    private ElapsedTime runtime = new ElapsedTime();
    Hardware robot = new Hardware(this);
    ElapsedTime time = new ElapsedTime();

    Telemetry.Item status;

    private Telemetry.Item teleopEncoderLog = null;

    public static final double DRIVE_SPEED = 1900;

    public static final double encoderResolution = 1425.1;

    public double armDoEncode = 0;

    @Override
    public void runOpMode() {
        telemetry.addData("<h2>BaseTeleOp</h2>", "initializing");
        telemetry.addLine("resetting time...");
        robot.autonomous = true;
        time.reset();
        telemetry.addLine("initializing robot...");
        robot.init();
        //robot.arm.slide.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        //robot.arm.slide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        //robot.arm.slide.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        //robot.arm.pivot.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        //telemetry.addLine("waiting for opencv...");
        //while (robot.zone==0) {}
        telemetry.addLine("READY");
        //status = telemetry.addData("<h2>Pipeline</h2>", "initializing");
        telemetry.update();
        waitForStart();
        time.reset();
        telemetry.update();
    }

    public void driveBasic(float speed) {
        robot.drivetrain.fl.setPower(speed);
        robot.drivetrain.fr.setPower(speed);
        robot.drivetrain.bl.setPower(speed);
        robot.drivetrain.br.setPower(speed);
    }

    public void turnToHeading(double wanted) {
        while (opModeIsActive() && robot.drivetrain.autoTurnToHeading(wanted));
        sleep(400);
    }

    public void encoderDrive(double speed, double frontLeftInches, double frontRightInches, double backLeftInches, double backRightInches, double timeoutSeconds) {
        if (opModeIsActive()) {
            robot.drivetrain.encoderSet(speed, frontLeftInches, frontRightInches, backLeftInches, backRightInches);
            runtime.reset();
            log("started drive!");
            sleep(50);
            robot.drivetrain.areTheMotorsBusy(); // I DON'T KNOW WHY BUT THIS FIXES EVERYTHING
            while ( (opModeIsActive() &&
                    robot.drivetrain.areTheMotorsBusy())
                    && (runtime.seconds() < timeoutSeconds)

            ){
                sleep(20); // does this need to be here?
                //periodic();
                //teleopEncoderLog = telemetry.addData("bl velocity", robot.drivetrain.bl.getVelocity());
                //teleopEncoderLog = telemetry.addData("br velocity", robot.drivetrain.br.getVelocity());
                //teleopEncoderLog = telemetry.addData("fl velocity", robot.drivetrain.fl.getVelocity());
                //teleopEncoderLog = telemetry.addData("fr velocity", robot.drivetrain.fr.getVelocity());
                //teleopEncoderLog = telemetry.addData("bl position", robot.drivetrain.bl.getCurrentPosition());
                //teleopEncoderLog = telemetry.addData("br position", robot.drivetrain.br.getCurrentPosition());
                //teleopEncoderLog = telemetry.addData("fl position", robot.drivetrain.fl.getCurrentPosition());
                //teleopEncoderLog = telemetry.addData("fr position", robot.drivetrain.fr.getCurrentPosition());
                //telemetry.update();
            }
            log("finished drive!");
            //log(opModeIsActive() + " " + robot.drivetrain.areTheMotorsBusy() + " " + (runtime.seconds() < timeoutSeconds));
            robot.drivetrain.autoStopTheMotors();
            sleep(300);
        }
    }
    @SuppressLint("DefaultLocale")
    public void log(String str) {
        str = String.format("[%.2f s]:", time.seconds()) + str;
        System.out.println("!!!!! TELEOP LOG: !!!!!: " + str);
        robot.log.add(str);
    }
    
    public void moveSlide(double distance,double power) {
        robot.arm.slide.setTargetPosition((int) (distance * encoderResolution));

        robot.arm.slide.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        robot.arm.slide.setPower(power);

    }
    public void movePivot(double distance,double power) {
        robot.arm.pivot.setTargetPosition((int) (distance * encoderResolution));

        robot.arm.pivot.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        robot.arm.pivot.setPower(power);

    }
    public void waitPivot() {
        while(robot.arm.pivot.isBusy());
    }
    public void waitSlide() {
        while(robot.arm.slide.isBusy());
    }

    public void debug(String message){
        super.telemetry.addLine(message);
        super.telemetry.update();
    }

    public void drive(double x,double y,double rx) {
        double denominator = JavaUtil.maxOfList(JavaUtil.createListWith(JavaUtil.sumOfList(JavaUtil.createListWith(Math.abs(y), Math.abs(x), Math.abs(rx))), 1));
        robot.drivetrain.fl.setPower(((y - x) - rx) / denominator);
        robot.drivetrain.fr.setPower((y + x + rx) / denominator);
        robot.drivetrain.bl.setPower(((y + x) - rx) / denominator);
        robot.drivetrain.br.setPower(((y - x) + rx) / denominator);
    }

    public void closeClaw() {
        robot.arm.claw.setPosition(CLAW_CLOSE_POSITION);
    }
    public void openClaw() {
        robot.arm.claw.setPosition(CLAW_OPEN_POSITION);
    }
}
