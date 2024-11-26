package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

@Autonomous(name = "ITDAuto1 (Blocks to Java)")
public class ITDAuto1 extends LinearOpMode {
  private ElapsedTime runtime = new ElapsedTime();

  private DcMotor fr;
  private DcMotor bl;
  private DcMotor fl;
  private DcMotor br;

  double COUNTS_PER_INCH;

  /**
   * This sample contains the bare minimum Blocks for any regular OpMode. The 3 blue
   * Comment Blocks show where to place Initialization code (runs once, after touching the
   * DS INIT button, and before touching the DS Start arrow), Run code (runs once, after
   * touching Start), and Loop code (runs repeatedly while the OpMode is active, namely not
   * Stopped).
   */
  @Override
  public void runOpMode() {
    double COUNTS_PER_MOTOR_REV;
    int DRIVE_GEAR_REDUCTION;
    double WHEEL_DIAMETER_INCHES;

    fr = hardwareMap.get(DcMotor.class, "fr");
    bl = hardwareMap.get(DcMotor.class, "bl");
    fl = hardwareMap.get(DcMotor.class, "fl");
    br = hardwareMap.get(DcMotor.class, "br");

    COUNTS_PER_MOTOR_REV = 537.7;
    DRIVE_GEAR_REDUCTION = 1;
    WHEEL_DIAMETER_INCHES = 3.779527559;
    COUNTS_PER_INCH = (COUNTS_PER_MOTOR_REV * DRIVE_GEAR_REDUCTION) / (WHEEL_DIAMETER_INCHES * Math.PI);
    fr.setDirection(DcMotor.Direction.REVERSE);
    bl.setDirection(DcMotor.Direction.REVERSE);
    // Put initialization blocks here.
    waitForStart();
    if (opModeIsActive()) {
      // Put run blocks here.
      encoderDrive(0.3,-28,-28,-28,-28,4);
      encoderDrive(0.3,44,-44,-44,44,4);
      while (opModeIsActive()) {
        // Put loop blocks here.
        telemetry.update();
      }
    }
  }

  /**
   * Describe this function...
   */
  private void encoderDrive(double speed, double frontLeftDistance, double frontRightDistance, double backLeftDistance, double backRightDistance, double timeoutSeconds) {

    fl.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
    fr.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
    bl.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
    br.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
    fl.setTargetPosition((int) (fl.getCurrentPosition() + frontLeftDistance * COUNTS_PER_INCH));
    fr.setTargetPosition((int) (fr.getCurrentPosition() + frontRightDistance * COUNTS_PER_INCH));
    bl.setTargetPosition((int) (bl.getCurrentPosition() + backLeftDistance * COUNTS_PER_INCH));
    br.setTargetPosition((int) (br.getCurrentPosition() + backRightDistance * COUNTS_PER_INCH));
    fl.setMode(DcMotor.RunMode.RUN_TO_POSITION);
    fr.setMode(DcMotor.RunMode.RUN_TO_POSITION);
    bl.setMode(DcMotor.RunMode.RUN_TO_POSITION);
    br.setMode(DcMotor.RunMode.RUN_TO_POSITION);
    fl.setPower(Math.abs(speed));
    fr.setPower(Math.abs(speed));
    bl.setPower(Math.abs(speed));
    br.setPower(Math.abs(speed));
    runtime.reset();
    while (opModeIsActive() && (fl.isBusy() || fr.isBusy() || bl.isBusy() || br.isBusy()) && (runtime.seconds()<timeoutSeconds)) {
      idle();
    }
  }
  
  
}
