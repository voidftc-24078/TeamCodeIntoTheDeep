package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
//import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.Arm;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Imu;

import java.util.List;
public class Jeffery {
    OpMode opMode;
    public Telemetry telemetry;
    public HardwareMap hwMap;
    public static final double encoderResolution = 1425.1;

    public Jeffery(OpMode opmode) {
        opMode = opmode;
    }

    public boolean autonomous = false;
    public Telemetry.Log log;
    public DcMotorEx slide;
    public DcMotorEx pivot;
    public Servo wrist;
    public Servo claw;

    public Drivetrain drivetrain = new Drivetrain(this);
    public Imu imu = new Imu(this);
    public Arm arm;

    public void init() {
        telemetry = opMode.telemetry;
        telemetry.setMsTransmissionInterval(100);
        log = telemetry.log();
        hwMap = opMode.hardwareMap;

        slide = hwMap.get(DcMotorEx.class, "slide");
        pivot = hwMap.get(DcMotorEx.class, "pivot");
        wrist = hwMap.get(Servo .class, "wrist");
        claw = hwMap.get(Servo.class, "claw");

        slide.setDirection(DcMotor.Direction.REVERSE);
        pivot.setDirection(DcMotor.Direction.FORWARD);
        // default  the runmode to RUN_USING_ENCODER for now, Hardware can define otherwise
        slide.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        pivot.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        slide.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        pivot.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        arm = new Arm(slide,pivot,wrist,claw,encoderResolution);

    }

}
