package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.Arm;
import org.firstinspires.ftc.teamcode.subsystems.Grip;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Imu;

public class Jeffery {
    OpMode opMode;
    public Telemetry telemetry;
    private Telemetry.Item drivetrainTelemetry = null;
    public HardwareMap hwMap;
    public static final double encoderResolution = 1425.1;

    public Jeffery(OpMode opmode) {
        opMode = opmode;
    }

    public boolean autonomous = false;
    public DcMotorEx slideMotor;
    public DcMotorEx pivotMotor;
    public Servo wristServo;
    public Servo clawServo;

    public DcMotorEx fl;
    public DcMotorEx fr;
    public DcMotorEx bl;
    public DcMotorEx br;

    // Subsystems
    public Arm arm;
    public Drivetrain drivetrain;
    public Imu imu;
    public Grip grip;

    public IMU IMU;

    public void init() {
        telemetry = opMode.telemetry;
        telemetry.setMsTransmissionInterval(100);
        hwMap = opMode.hardwareMap;

        slideMotor = hwMap.get(DcMotorEx.class, "slide");
        pivotMotor = hwMap.get(DcMotorEx.class, "pivot");
        wristServo = hwMap.get(Servo .class, "wrist");
        clawServo = hwMap.get(Servo.class, "claw");

        slideMotor.setDirection(DcMotor.Direction.REVERSE);
        pivotMotor.setDirection(DcMotor.Direction.REVERSE);
        // default  the runmode to RUN_USING_ENCODER for now, Hardware can define otherwise
        //slide.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        //pivot.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        slideMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        pivotMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        slideMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        pivotMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        slideMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        pivotMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // get hardware mapping for each motor
        fl = hwMap.get(DcMotorEx.class, "fl");
        fr = hwMap.get(DcMotorEx.class, "fr");
        bl = hwMap.get(DcMotorEx.class, "bl");
        br = hwMap.get(DcMotorEx.class, "br");

        // make sure that the front-left motor is running in reverse,
        // as that's what makes it work.
        fl.setDirection(DcMotor.Direction.REVERSE);
        fr.setDirection(DcMotor.Direction.FORWARD);
        bl.setDirection(DcMotor.Direction.FORWARD);
        br.setDirection(DcMotor.Direction.REVERSE);

        // by default, the robot will run using encoders.
        // this can be disabled with the "disableEncoders" class
        fl.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        fr.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        bl.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        br.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
// can u see this
        // default settings for motor zero power
        // the motors will brake when speed is set to 0.
        bl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        br.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        fl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        fr.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        IMU = hwMap.get(IMU.class, "imu");

        arm = new Arm(slideMotor, pivotMotor,opMode.telemetry);
        imu = new Imu(IMU, opMode.telemetry);
        drivetrain = new Drivetrain(fl,fr,bl,br,encoderResolution,drivetrainTelemetry,imu);
        grip = new Grip(clawServo,wristServo,telemetry);

        arm.init();
        imu.init();
        drivetrain.init();
    }

}
