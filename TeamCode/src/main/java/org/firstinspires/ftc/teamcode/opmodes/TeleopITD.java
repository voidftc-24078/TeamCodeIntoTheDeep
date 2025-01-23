package org.firstinspires.ftc.teamcode.opmodes;

import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.RepeatCommand;
import com.arcrobotics.ftclib.command.button.Button;
import com.arcrobotics.ftclib.command.button.GamepadButton;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Commands;
import org.firstinspires.ftc.teamcode.states.PivotState;
import org.firstinspires.ftc.teamcode.states.WristState;

@TeleOp(name="TeleopITD")
public class TeleopITD extends BaseOpMode {
    Commands commands;
    @Override
    public void initialize() {
        commands = new Commands(robot,driver,slideAdjustSpeed);
        Button dpadDown = new GamepadButton(driver, GamepadKeys.Button.DPAD_DOWN);
        Button dpadUp = new GamepadButton(driver, GamepadKeys.Button.DPAD_UP);
        Button xButton = new GamepadButton(driver, GamepadKeys.Button.X);
        Button aButton = new GamepadButton(driver, GamepadKeys.Button.A);
        Button bButton = new GamepadButton(driver, GamepadKeys.Button.B);
        Button yButton = new GamepadButton(driver, GamepadKeys.Button.Y);
        Button rb = new GamepadButton(driver, GamepadKeys.Button.RIGHT_BUMPER);
        Button lb = new GamepadButton(driver, GamepadKeys.Button.LEFT_BUMPER);
        Button select = new GamepadButton(driver, GamepadKeys.Button.BACK);
        commandScheduler.schedule(commands.initCommand);
        aButton.toggleWhenActive(
                new InstantCommand(() -> robot.grip.setWrist(WristState.UP)),
                new InstantCommand(() -> robot.grip.setWrist(WristState.DOWN))
        );
        dpadUp.whenHeld(new RepeatCommand(new InstantCommand(() ->
            robot.arm.adjustPivot(pivotAdjustSpeed)
        )));
        dpadDown.whenHeld(new RepeatCommand(new InstantCommand(() ->
            robot.arm.adjustPivot(-pivotAdjustSpeed)
        )));
        rb.toggleWhenActive(new InstantCommand(() ->
            robot.grip.toggleClaw()
        ));
        lb.toggleWhenActive(commands.goHighBasketCommand, commands.getDownFromBasketCommand);
        xButton.whenPressed(commands.intakeCommand);
        yButton.whenPressed(commands.initCommand);
        select.whenPressed(new InstantCommand(() ->
            robot.arm.setPivot(PivotState.DOWN)
        ));
        commandScheduler.schedule(new RepeatCommand(commands.slideAdjustCommand));
    }
    @Override
    public void periodic() {
        drive(-gamepad1.left_stick_x * 1.1, -gamepad1.left_stick_y, gamepad1.right_stick_x * 0.7);
    }
}