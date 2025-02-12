package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.Arm;
import org.firstinspires.ftc.teamcode.subsystems.Grip;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Hang;
import org.firstinspires.ftc.teamcode.subsystems.Imu;
import org.firstinspires.ftc.teamcode.subsystems.Odometry;
import org.firstinspires.ftc.teamcode.util.AbsoluteAnalogEncoder;
import org.firstinspires.ftc.teamcode.util.Encoder;
import org.firstinspires.ftc.teamcode.util.LynxModuleUtil;

import java.util.Arrays;
import java.util.List;

public class Jeffery {
    OpMode opMode;
    public Telemetry telemetry;
    private static Jeffery instance = null;
    private Telemetry.Item drivetrainTelemetry = null;
    public HardwareMap hwMap;
    public static final double encoderResolution = 1425.1;

    public Jeffery(OpMode opmode) {
        opMode = opmode;
    }
    public DcMotorEx slideMotor;
    public DcMotorEx pivotMotor;
    public CRServo wristCRServo;
    public Servo clawServo;

    public DcMotorEx fl, fr, bl, br;

    private Encoder xodo_l, xodo_r, yodo;

    private List<DcMotorEx> motors;

    public DcMotorEx leftLift, rightLift;
    public TouchSensor armEndStop;
    // Subsystems
    public Arm arm;
    public Drivetrain drivetrain;
    public Imu imu;
    public Grip grip;
    public Odometry odometry;
    public Hang hang;

    public IMU IMU;

    public AnalogInput wristAnalog;
    public AbsoluteAnalogEncoder wristEncoder;

    private VoltageSensor batteryVoltageSensor;

    public void init() {
        instance = this;
        telemetry = opMode.telemetry;
        telemetry.setMsTransmissionInterval(100);
        hwMap = opMode.hardwareMap;

        // Arm
        slideMotor = hwMap.get(DcMotorEx.class, "slide");
        pivotMotor = hwMap.get(DcMotorEx.class, "pivot");
        wristCRServo = hwMap.get(CRServo.class, "wrist");
        clawServo = hwMap.get(Servo.class, "claw");

        wristAnalog = hwMap.get(AnalogInput.class, "wristAnalog");
        wristEncoder = new AbsoluteAnalogEncoder(wristAnalog);

        slideMotor.setDirection(DcMotor.Direction.REVERSE);
        pivotMotor.setDirection(DcMotor.Direction.REVERSE);
        slideMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        pivotMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        slideMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        pivotMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        slideMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        pivotMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Drivetrain
        // get hardware mapping for each motor
        fl = hwMap.get(DcMotorEx.class, "fl");
        fr = hwMap.get(DcMotorEx.class, "fr");
        bl = hwMap.get(DcMotorEx.class, "bl");
        br = hwMap.get(DcMotorEx.class, "br");

        leftLift = hwMap.get(DcMotorEx.class, "leftLift");
        rightLift = hwMap.get(DcMotorEx.class, "rightLift");

        leftLift.setDirection(DcMotorSimple.Direction.REVERSE);
        rightLift.setDirection(DcMotorSimple.Direction.REVERSE);
        slideMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        pivotMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        slideMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        pivotMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        slideMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        pivotMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // stuff from rr
        LynxModuleUtil.ensureMinimumFirmwareVersion(hwMap);

        batteryVoltageSensor = hwMap.voltageSensor.iterator().next();

        for (LynxModule module : hwMap.getAll(LynxModule.class)) {
            module.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        motors = Arrays.asList(fl, bl, br, fr);

        // reverse some of the motors..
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

        // Odometry
        xodo_l = new Encoder(br);
        xodo_r = new Encoder(fl);
        yodo = new Encoder(fr);

        // IMU
        IMU = hwMap.get(IMU.class, "imu");

        // Touch sensor
        armEndStop = hwMap.get(TouchSensor.class, "armEndStop");

        // Subsystems
        arm = new Arm(slideMotor, pivotMotor,opMode.telemetry, armEndStop);
        imu = new Imu(IMU, opMode.telemetry);
        drivetrain = new Drivetrain(fl,fr,bl,br,encoderResolution,drivetrainTelemetry,imu);
        grip = new Grip(clawServo, wristCRServo, telemetry, arm, wristEncoder);
        odometry = new Odometry(hwMap,fl,fr,bl,br,batteryVoltageSensor, xodo_l, xodo_r,yodo);
        hang = new Hang(leftLift, rightLift, telemetry);

        // Init Subsystems
        arm.init();
        grip.init();
        imu.init();
        drivetrain.init();
        hang.init();
    }

    public void loop() {
        odometry.update();
    }

    public static synchronized Jeffery getInstance(){return instance;}
}
