package org.firstinspires.ftc.teamcode.opmodes;

import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.button.Button;
import com.arcrobotics.ftclib.command.button.GamepadButton;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name="MotorTest")
public class MotorTest extends BaseOpMode {
    @Override
    public void initialize() {
        Button xButton = new GamepadButton(driver, GamepadKeys.Button.X);
        Button aButton = new GamepadButton(driver, GamepadKeys.Button.A);
        Button bButton = new GamepadButton(driver, GamepadKeys.Button.B);
        Button yButton = new GamepadButton(driver, GamepadKeys.Button.Y);
        xButton.whenPressed(new InstantCommand(() -> robot.fl.setPower(0.5)));
        xButton.whenReleased(new InstantCommand(() -> robot.fl.setPower(0)));
        yButton.whenPressed(new InstantCommand(() -> robot.fr.setPower(0.5)));
        yButton.whenReleased(new InstantCommand(() -> robot.fr.setPower(0)));
        aButton.whenPressed(new InstantCommand(() -> robot.bl.setPower(0.5)));
        aButton.whenReleased(new InstantCommand(() -> robot.bl.setPower(0)));
        bButton.whenPressed(new InstantCommand(() -> robot.br.setPower(0.5)));
        bButton.whenReleased(new InstantCommand(() -> robot.br.setPower(0)));
    }
}
