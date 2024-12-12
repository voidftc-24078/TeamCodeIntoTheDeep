package org.firstinspires.ftc.teamcode;

import android.annotation.SuppressLint;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

//import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.hardware.Hardware;

@Disabled
@Autonomous(name="DO NOT USE!!! AUTO BASE LIBRARY !!!!")
public class BaseAuto extends LinearOpMode {
    public static double CLAW_OPEN_POSITION=0.55;
    public static double CLAW_CLOSE_POSITION=0.54;
    private ElapsedTime runtime = new ElapsedTime();
    Hardware robot = new Hardware(this);
    ElapsedTime time = new ElapsedTime();

    Telemetry.Item status;

    private Telemetry.Item autoEncoderLog = null;

    public static final double DRIVE_SPEED = 1900;

    public static final double encoderResolution = 1425.1;

    public double armDoEncode = 0;

    @Override
    public void runOpMode() {
        telemetry.addData("<h2>BaseAuto</h2>", "initializing");
        telemetry.addLine("resetting time...");
        robot.autonomous = true;
        time.reset();
        telemetry.addLine("initializing robot...");
        robot.init();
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
                //autoEncoderLog = telemetry.addData("bl velocity", robot.drivetrain.bl.getVelocity());
                //autoEncoderLog = telemetry.addData("br velocity", robot.drivetrain.br.getVelocity());
                //autoEncoderLog = telemetry.addData("fl velocity", robot.drivetrain.fl.getVelocity());
                //autoEncoderLog = telemetry.addData("fr velocity", robot.drivetrain.fr.getVelocity());
                //autoEncoderLog = telemetry.addData("bl position", robot.drivetrain.bl.getCurrentPosition());
                //autoEncoderLog = telemetry.addData("br position", robot.drivetrain.br.getCurrentPosition());
                //autoEncoderLog = telemetry.addData("fl position", robot.drivetrain.fl.getCurrentPosition());
                //autoEncoderLog = telemetry.addData("fr position", robot.drivetrain.fr.getCurrentPosition());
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
        System.out.println("!!!!! AUTO LOG: !!!!!: " + str);
        robot.log.add(str);
    }
    
    public void moveSlide(double distance,double power) {
        robot.arm.slide.setTargetPosition((int) (distance * encoderResolution));

        robot.arm.slide.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        for(double i=0;i<power;i=i+0.1){
           robot.arm.slide.setPower(i);
           sleep(10);
        }
        //robot.arm.slide.setPower(power);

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
    public void closeClaw() {
        robot.arm.claw.setPosition(CLAW_CLOSE_POSITION);
    }
    public void openClaw() {
        robot.arm.claw.setPosition(CLAW_OPEN_POSITION);
    }

    public void waitWrist(double pos) {while(robot.arm.wrist.getPosition()!=pos){}}
    public void waitClaw(double pos) {while (robot.arm.claw.getPosition()!= pos){}}
}
