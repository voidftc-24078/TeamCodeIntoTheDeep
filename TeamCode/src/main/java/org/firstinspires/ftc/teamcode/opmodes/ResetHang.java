package org.firstinspires.ftc.teamcode.opmodes;

import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.button.Button;
import com.arcrobotics.ftclib.command.button.GamepadButton;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name="ResetHang")
public class ResetHang extends BaseOpMode {
    @Override
    public void initialize() {
        Button aButton = new GamepadButton(driver, GamepadKeys.Button.A);
        aButton.whenPressed(new InstantCommand(() -> {
            robot.hang.leftLift.setPower(-1);
            robot.hang.rightLift.setPower(-1);
        }));
        aButton.whenReleased(new InstantCommand(() -> {
            robot.hang.leftLift.setPower(0);
            robot.hang.rightLift.setPower(0);
        }));
    }
}
