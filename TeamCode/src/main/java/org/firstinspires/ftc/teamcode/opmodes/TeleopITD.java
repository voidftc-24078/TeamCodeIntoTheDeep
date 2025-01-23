package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.RepeatCommand;
import com.arcrobotics.ftclib.command.WaitCommand;
import com.arcrobotics.ftclib.command.button.Button;
import com.arcrobotics.ftclib.command.button.GamepadButton;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.arcrobotics.ftclib.geometry.Rotation2d;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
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
        Button back = new GamepadButton(driver, GamepadKeys.Button.BACK);
        Button start = new GamepadButton(driver, GamepadKeys.Button.START);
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
        bButton.whenPressed(new InstantCommand(() ->
            robot.arm.setPivot(PivotState.DOWN)
        ));

        commandScheduler.schedule(new RepeatCommand(commands.slideAdjustCommand));
        start.whenHeld(new RepeatCommand(new InstantCommand(() ->
                robot.hang.adjust(hangAdjustSpeed)
        )));
        back.whenHeld(new RepeatCommand(new InstantCommand(() ->
                robot.hang.adjust(-hangAdjustSpeed)
        )));
    }
    @Override
    public void periodic() {
        robot.odometry.setWeightedDrivePower(new Pose2d(driver.getLeftY(), -driver.getLeftX(), Math.toRadians(driver.getRightX()*turnSpeed)));
//        drive(-gamepad1.left_stick_x * 1.1, -gamepad1.left_stick_y, gamepad1.right_stick_x * 0.7);
    }
}