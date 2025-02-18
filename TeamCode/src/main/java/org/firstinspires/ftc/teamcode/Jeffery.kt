package org.firstinspires.ftc.teamcode

import com.acmerobotics.roadrunner.geometry.Pose2d
import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.IMU
import com.qualcomm.robotcore.hardware.Servo
import com.qualcomm.robotcore.hardware.TouchSensor
import com.qualcomm.robotcore.hardware.VoltageSensor
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.teamcode.subsystems.Arm
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain
import org.firstinspires.ftc.teamcode.subsystems.Grip
import org.firstinspires.ftc.teamcode.subsystems.Hang
import org.firstinspires.ftc.teamcode.subsystems.Imu
import org.firstinspires.ftc.teamcode.subsystems.Odometry
import org.firstinspires.ftc.teamcode.util.Encoder
import org.firstinspires.ftc.teamcode.util.LynxModuleUtil
import java.util.Arrays

class Jeffery(val opMode: OpMode) {
    lateinit var telemetry: Telemetry
    private val drivetrainTelemetry: Telemetry.Item? = null
    lateinit var hwMap: HardwareMap
    lateinit var slideMotor: DcMotorEx
    lateinit var pivotMotor: DcMotorEx
    lateinit var wristServo: Servo
    lateinit var clawServo: Servo

    lateinit var fl: DcMotorEx
    lateinit var fr: DcMotorEx 
    lateinit var bl: DcMotorEx
    lateinit var br: DcMotorEx

    lateinit var xodo_l: Encoder
    lateinit var xodo_r: Encoder
    lateinit var yodo: Encoder

    lateinit var motors: List<DcMotorEx>

    lateinit var leftLift: DcMotorEx
    lateinit var rightLift: DcMotorEx
    lateinit var armEndStop: TouchSensor

    // Subsystems
    lateinit var arm: Arm
    lateinit var drivetrain: Drivetrain
    lateinit var imu: Imu
    lateinit var grip: Grip
    lateinit var odometry: Odometry
    lateinit var hang: Hang

    lateinit var theImu: IMU

//    var auto = false

    lateinit var batteryVoltageSensor: VoltageSensor

    var lastPose = Pose2d(0.0,0.0,0.0)

    fun init() {
        instance = this
        telemetry = opMode.telemetry
        telemetry.setMsTransmissionInterval(100)
        hwMap = opMode.hardwareMap

        // Arm
        slideMotor = hwMap.get(DcMotorEx::class.java, "slide")
        pivotMotor = hwMap.get(DcMotorEx::class.java, "pivot")
        wristServo = hwMap.get(Servo::class.java, "wrist")
        clawServo = hwMap.get(Servo::class.java, "claw")

        slideMotor.setDirection(DcMotorSimple.Direction.FORWARD)
        pivotMotor.setDirection(DcMotorSimple.Direction.REVERSE)
        slideMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER)
        pivotMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER)
        slideMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER)
        pivotMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER)
        slideMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE)
        pivotMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE)

        // Drivetrain
        // get hardware mapping for each motor
        fl = hwMap.get(DcMotorEx::class.java, "fl")
        fr = hwMap.get(DcMotorEx::class.java, "fr")
        bl = hwMap.get(DcMotorEx::class.java, "bl")
        br = hwMap.get(DcMotorEx::class.java, "br")

        leftLift = hwMap.get(DcMotorEx::class.java, "leftLift")
        rightLift = hwMap.get(DcMotorEx::class.java, "rightLift")

        leftLift.setDirection(DcMotorSimple.Direction.REVERSE)
        rightLift.setDirection(DcMotorSimple.Direction.REVERSE)

        // stuff from rr
        LynxModuleUtil.ensureMinimumFirmwareVersion(hwMap)

        batteryVoltageSensor = hwMap.voltageSensor.iterator().next()

        for (module in hwMap.getAll(LynxModule::class.java)) {
            module.bulkCachingMode = LynxModule.BulkCachingMode.AUTO
        }

        motors = Arrays.asList(fl, bl, br, fr)

        // reverse some of the motors..
        fl.setDirection(DcMotorSimple.Direction.REVERSE)
        fr.setDirection(DcMotorSimple.Direction.FORWARD)
        bl.setDirection(DcMotorSimple.Direction.FORWARD)
        br.setDirection(DcMotorSimple.Direction.REVERSE)

        for (motor in motors) {
            val motorConfigurationType = motor.motorType.clone()
            motorConfigurationType.achieveableMaxRPMFraction = 1.0
            motor.motorType = motorConfigurationType
            motor.mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
            // default settings for motor zero power
            // the motors will brake when speed is set to 0.
            motor.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE
        }

        // Odometry
        xodo_l = Encoder(br)
        xodo_r = Encoder(fl)
        yodo = Encoder(fr)

        // IMU
        theImu = hwMap.get(IMU::class.java, "imu")

        // Touch sensor
        armEndStop = hwMap.get(TouchSensor::class.java, "armEndStop")

        // Subsystems
        arm = Arm(slideMotor, pivotMotor, opMode.telemetry, armEndStop)
        imu = Imu(theImu, opMode.telemetry)
        odometry = Odometry(hwMap, fl, fr, bl, br, batteryVoltageSensor, xodo_l, xodo_r, yodo)
        drivetrain = Drivetrain(fl, fr, bl, br, odometry, telemetry)
        grip = Grip(clawServo, wristServo, telemetry)
        hang = Hang(leftLift, rightLift, telemetry)

        // Init Subsystems
        arm.init()
        imu.init()
        hang.init()
    }

    fun loop() {
        odometry.update()
    }

//    fun opModeInit() {
//        grip.auto = auto
//    }

    companion object {
        lateinit var instance: Jeffery
            private set
        const val encoderResolution: Double = 1425.1
    }
}
