package org.firstinspires.ftc.teamcode.opmodes

import com.arcrobotics.ftclib.command.InstantCommand
import com.arcrobotics.ftclib.command.button.Button
import com.arcrobotics.ftclib.command.button.GamepadButton
import com.arcrobotics.ftclib.gamepad.GamepadKeys
import com.qualcomm.robotcore.eventloop.opmode.TeleOp

@TeleOp(name = "ResetHang")
class ResetHang : BaseOpMode() {
    override fun initialize() {
        val aButton: Button = GamepadButton(driver, GamepadKeys.Button.A)
        aButton.whenPressed(InstantCommand({
            robot.hang.leftLift.power = -1.0
            robot.hang.rightLift.power = -1.0
        }))
        aButton.whenReleased(InstantCommand({
            robot.hang.leftLift.power = 0.0
            robot.hang.rightLift.power = 0.0
        }))
    }
}
