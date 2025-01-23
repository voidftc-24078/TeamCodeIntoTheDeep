package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.Arm;
import org.firstinspires.ftc.teamcode.subsystems.Grip;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Imu;
import org.firstinspires.ftc.teamcode.subsystems.Odometry;
import org.firstinspires.ftc.teamcode.util.LynxModuleUtil;

import java.util.Arrays;
import java.util.List;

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

    private List<DcMotorEx> motors;

    // Subsystems
    public Arm arm;
    public Drivetrain drivetrain;
    public Imu imu;
    public Grip grip;
    public Odometry odometry;

    public IMU IMU;

    private VoltageSensor batteryVoltageSensor;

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

        LynxModuleUtil.ensureMinimumFirmwareVersion(hwMap);

        batteryVoltageSensor = hwMap.voltageSensor.iterator().next();

        for (LynxModule module : hwMap.getAll(LynxModule.class)) {
            module.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        motors = Arrays.asList(fl, bl, br, fr);

        fl.setDirection(DcMotor.Direction.REVERSE);
        fr.setDirection(DcMotor.Direction.FORWARD);
        bl.setDirection(DcMotor.Direction.FORWARD);
        br.setDirection(DcMotor.Direction.REVERSE);

        for (DcMotorEx motor : motors) {
            MotorConfigurationType motorConfigurationType = motor.getMotorType().clone();
            motorConfigurationType.setAchieveableMaxRPMFraction(1.0);
            motor.setMotorType(motorConfigurationType);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            // default settings for motor zero power
            // the motors will brake when speed is set to 0.
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        IMU = hwMap.get(IMU.class, "imu");

        arm = new Arm(slideMotor, pivotMotor,opMode.telemetry);
        imu = new Imu(IMU, opMode.telemetry);
        drivetrain = new Drivetrain(fl,fr,bl,br,encoderResolution,drivetrainTelemetry,imu);
        grip = new Grip(clawServo,wristServo,telemetry);
        odometry = new Odometry(hwMap,fl,fr,bl,br,batteryVoltageSensor);

        arm.init();
        imu.init();
        drivetrain.init();
    }

}
