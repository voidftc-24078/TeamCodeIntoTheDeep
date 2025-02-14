package org.firstinspires.ftc.teamcode.opmodes

import com.acmerobotics.roadrunner.geometry.Pose2d
import com.arcrobotics.ftclib.command.InstantCommand
import com.arcrobotics.ftclib.command.RepeatCommand
import com.arcrobotics.ftclib.command.button.Button
import com.arcrobotics.ftclib.command.button.GamepadButton
import com.arcrobotics.ftclib.gamepad.GamepadKeys
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.teamcode.Commands
import org.firstinspires.ftc.teamcode.Trajectories
import org.firstinspires.ftc.teamcode.cmds.closeClaw
import org.firstinspires.ftc.teamcode.cmds.openClaw
import org.firstinspires.ftc.teamcode.states.HighLow
import org.firstinspires.ftc.teamcode.states.PivotState
import org.firstinspires.ftc.teamcode.states.WristState

@TeleOp(name = "TeleopITD")
class TeleopITD : BaseOpMode() {
    lateinit var cmds: Commands
    lateinit var traj: Trajectories

    override fun initialize() {
        robot.hang.isEnabled = true
        traj = Trajectories(robot, side)
        cmds = Commands(robot, traj, driver, slideAdjustSpeed)

        commandScheduler.schedule(RepeatCommand(cmds.slideAdjustCommand()))

        val dpadDown: Button = GamepadButton(driver, GamepadKeys.Button.DPAD_DOWN)
        val dpadUp: Button = GamepadButton(driver, GamepadKeys.Button.DPAD_UP)
        val xButton: Button = GamepadButton(driver, GamepadKeys.Button.X)
        val aButton: Button = GamepadButton(driver, GamepadKeys.Button.A)
        val bButton: Button = GamepadButton(driver, GamepadKeys.Button.B)
        val yButton: Button = GamepadButton(driver, GamepadKeys.Button.Y)
        val rb: Button = GamepadButton(driver, GamepadKeys.Button.RIGHT_BUMPER)
        val lb: Button = GamepadButton(driver, GamepadKeys.Button.LEFT_BUMPER)
        val back: Button = GamepadButton(driver, GamepadKeys.Button.BACK)
        val start: Button = GamepadButton(driver, GamepadKeys.Button.START)
        val leftStickClick: Button = GamepadButton(driver, GamepadKeys.Button.LEFT_STICK_BUTTON)
        val rightStickClick: Button = GamepadButton(driver, GamepadKeys.Button.RIGHT_STICK_BUTTON)

        aButton.toggleWhenActive(
            InstantCommand({ robot.grip.setWrist(WristState.UP) }),
            InstantCommand({ robot.grip.setWrist(WristState.DOWN) })
        )
        dpadUp.whenHeld(RepeatCommand(InstantCommand({ robot.arm.adjustPivot(pivotAdjustSpeed) })))
        dpadDown.whenHeld(RepeatCommand(InstantCommand({ robot.arm.adjustPivot(-pivotAdjustSpeed) })))
        rb.toggleWhenActive(closeClaw(), openClaw())
        lb.toggleWhenActive(cmds.goBasket(HighLow.HIGH), cmds.getDownFromBasketCommand())
        xButton.whenPressed(cmds.intakeCommand())
        yButton.whenPressed(cmds.pickupCommand())
        bButton.whenPressed(InstantCommand({ robot.arm.setPivot(PivotState.DOWN) }))

        leftStickClick.whenPressed(cmds.getSpecimen())
        rightStickClick.whenPressed(cmds.toggleSpecimen())
    }

    override fun start() {
        commandScheduler.schedule(
            robot.arm.resetArm().alongWith(
                cmds.initCommand()
            ))
    }

    override fun periodic() {
        robot.odometry.setWeightedDrivePower(
            Pose2d(
                driver.leftY,
                -driver.leftX,
                Math.toRadians(-driver.rightX * turnSpeed)
            )
        )
        val poseEstimate = robot.odometry.poseEstimate
        telemetry.addData("x", poseEstimate.x)
        telemetry.addData("y", poseEstimate.y)
        telemetry.addData("heading", poseEstimate.heading)
    }
}