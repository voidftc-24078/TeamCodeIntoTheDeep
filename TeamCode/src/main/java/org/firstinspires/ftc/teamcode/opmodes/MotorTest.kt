package org.firstinspires.ftc.teamcode.opmodes

import com.arcrobotics.ftclib.command.InstantCommand
import com.arcrobotics.ftclib.command.button.Button
import com.arcrobotics.ftclib.command.button.GamepadButton
import com.arcrobotics.ftclib.gamepad.GamepadKeys
import com.qualcomm.robotcore.eventloop.opmode.TeleOp

@TeleOp(name = "MotorTest")
class MotorTest : BaseOpMode() {
    override fun initialize() {
        val xButton: Button = GamepadButton(driver, GamepadKeys.Button.X)
        val aButton: Button = GamepadButton(driver, GamepadKeys.Button.A)
        val bButton: Button = GamepadButton(driver, GamepadKeys.Button.B)
        val yButton: Button = GamepadButton(driver, GamepadKeys.Button.Y)
        xButton.whenPressed(InstantCommand({ robot.fl.power = 0.5 }))
        xButton.whenReleased(InstantCommand({ robot.fl.power = 0.0 }))
        yButton.whenPressed(InstantCommand({ robot.fr.power = 0.5 }))
        yButton.whenReleased(InstantCommand({ robot.fr.power = 0.0 }))
        aButton.whenPressed(InstantCommand({ robot.bl.power = 0.5 }))
        aButton.whenReleased(InstantCommand({ robot.bl.power = 0.0 }))
        bButton.whenPressed(InstantCommand({ robot.br.power = 0.5 }))
        bButton.whenReleased(InstantCommand({ robot.br.power = 0.0 }))
    }
}
