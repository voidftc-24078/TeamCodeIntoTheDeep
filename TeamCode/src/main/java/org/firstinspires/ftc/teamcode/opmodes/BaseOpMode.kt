package org.firstinspires.ftc.teamcode.opmodes

import com.acmerobotics.dashboard.FtcDashboard
import com.acmerobotics.dashboard.config.Config
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry
import com.arcrobotics.ftclib.command.CommandScheduler
import com.arcrobotics.ftclib.gamepad.GamepadEx
import com.qualcomm.robotcore.eventloop.opmode.Disabled
import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.util.ElapsedTime
import org.firstinspires.ftc.robotcore.external.JavaUtil
import org.firstinspires.ftc.teamcode.Jeffery
import org.firstinspires.ftc.teamcode.PoseStorage
import org.firstinspires.ftc.teamcode.states.Alliance
import org.firstinspires.ftc.teamcode.states.Side
import kotlin.math.abs

@Disabled
open class BaseOpMode : OpMode() {
    var alliance: Alliance? = null
    var side: Side? = null
    private val runtime = ElapsedTime()
    lateinit var robot: Jeffery
    lateinit var timer: ElapsedTime

    lateinit var commandScheduler: CommandScheduler
    lateinit var driver: GamepadEx

    open fun initialize() {
    }

    override fun init() {
        timer = ElapsedTime()
        driver = GamepadEx(gamepad1)

        CommandScheduler.getInstance().reset()
        commandScheduler = CommandScheduler.getInstance()

        this.telemetry = MultipleTelemetry(FtcDashboard.getInstance().telemetry, telemetry)

        timer.reset()

        robot = Jeffery(this)
        robot.init()

        initialize()

        if (!robot.auto) {
            robot.odometry.poseEstimate = PoseStorage.pose
        }
    }

    fun driveBasic(speed: Float) {
        robot.drivetrain.fl.power = speed.toDouble()
        robot.drivetrain.fr.power = speed.toDouble()
        robot.drivetrain.bl.power = speed.toDouble()
        robot.drivetrain.br.power = speed.toDouble()
    }

    fun drive(x: Double, y: Double, rx: Double) {
        val denominator = JavaUtil.maxOfList(
            JavaUtil.createListWith(
                JavaUtil.sumOfList(
                    JavaUtil.createListWith(
                        abs(y), abs(x), abs(rx)
                    )
                ), 1
            )
        )
        robot.drivetrain.fl.power = ((y - x) - rx) / denominator
        robot.drivetrain.fr.power = (y + x + rx) / denominator
        robot.drivetrain.bl.power = ((y + x) - rx) / denominator
        robot.drivetrain.br.power = ((y - x) + rx) / denominator
    }

    open fun periodic() {
    }

    override fun loop() {
        commandScheduler.run()
        PoseStorage.pose = robot.odometry.poseEstimate
        robot.loop()
        periodic()
    }

    companion object {
        @JvmField var pivotAdjustSpeed: Double = 0.5
        @JvmField var slideAdjustSpeed: Double = 0.1
        @JvmField var hangAdjustSpeed: Double = 0.01
        @JvmField var turnSpeed: Double = 50.0
    }
}
