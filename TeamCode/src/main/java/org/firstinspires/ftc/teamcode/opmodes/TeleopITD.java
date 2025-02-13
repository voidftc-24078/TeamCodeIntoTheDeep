package org.firstinspires.ftc.teamcode.opmodes;

import static org.firstinspires.ftc.teamcode.Commands.*;

import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.arcrobotics.ftclib.command.ConditionalCommand;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.RepeatCommand;
import com.arcrobotics.ftclib.command.ScheduleCommand;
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
        robot.hang.isEnabled=true;
        commands = new Commands(driver,slideAdjustSpeed);
        commands.init();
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
        Button leftStickClick = new GamepadButton(driver,GamepadKeys.Button.LEFT_STICK_BUTTON);
        Button rightStickClick = new GamepadButton(driver,GamepadKeys.Button.RIGHT_STICK_BUTTON);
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
        lb.toggleWhenActive(commands.goHighBasket(), commands.getDownFromBasketCommand());
        xButton.whenPressed(commands.intakeCommand());
        yButton.whenPressed(commands.pickupCommand());
        bButton.whenPressed(new InstantCommand(() ->
            robot.arm.setPivot(PivotState.DOWN)
        ));

        commandScheduler.schedule(new RepeatCommand(commands.slideAdjustCommand()));
        start.whenHeld(new InstantCommand(() -> robot.hang.setPower(1)));
        back.whenHeld(new InstantCommand(() -> robot.hang.setPower(-1)));
        start.whenReleased(new InstantCommand(()-> robot.hang.setPower(0)));
        back.whenReleased(new InstantCommand(()-> robot.hang.setPower(0)));
        leftStickClick.whenPressed(commands.getSpecimen());
        rightStickClick.whenPressed(commands.toggleSpecimen());
    }
    @Override
    public void start() {
        commandScheduler.schedule(robot.arm.resetArm.alongWith(commands.initCommand()));
    }
    @Override
    public void periodic() {
        robot.odometry.setWeightedDrivePower(new Pose2d(driver.getLeftY(), -driver.getLeftX(), Math.toRadians(-driver.getRightX()*turnSpeed)));
        Pose2d poseEstimate = robot.odometry.getPoseEstimate();
        telemetry.addData("x", poseEstimate.getX());
        telemetry.addData("y", poseEstimate.getY());
        telemetry.addData("heading", poseEstimate.getHeading());
        telemetry.addLine("hi!!");
    }
}