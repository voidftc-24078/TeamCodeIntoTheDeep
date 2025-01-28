package org.firstinspires.ftc.teamcode;

import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.command.WaitUntilCommand;
import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.states.ClawState;
import org.firstinspires.ftc.teamcode.states.PivotState;
import org.firstinspires.ftc.teamcode.states.SlideState;
import org.firstinspires.ftc.teamcode.states.WristState;

public class Commands {
    Jeffery robot;
    GamepadEx driver;

    double slideAdjustSpeed;
    public Commands(
            Jeffery Robot,
            GamepadEx Driver,
            double SlideAdjustSpeed
    ) {
        robot=Robot;
        driver=Driver;
        slideAdjustSpeed=SlideAdjustSpeed;
    }

    public boolean isBusy(Jeffery r) {
        return r.arm.pivotIsFinished
                && r.arm.slideIsFinished
                && r.grip.hasClawFinished()
                && r.grip.hasWristFinished();
    }

    public InstantCommand initCommand = new InstantCommand(() -> {
        robot.arm.setPivot(PivotState.DOWN);
        robot.arm.setSlide(SlideState.IN);
        robot.grip.setWrist(WristState.DRIVE);
    });

    public InstantCommand slideAdjustCommand = new InstantCommand(() -> {
            double vector = driver.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER) - driver.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER);
            robot.arm.adjustSlide(vector*slideAdjustSpeed);
    });

    public SequentialCommandGroup goHighBasket = new SequentialCommandGroup(
            new InstantCommand(() -> {
                // move the pivot and slide to go to the high basket, depositing back
                robot.arm.setPivot(PivotState.DEPOSITBACK);
                robot.arm.setSlide(SlideState.HIGHBASKET);
            }), new WaitUntilCommand(() -> robot.arm.slideIsFinished),
            new InstantCommand(() -> {
                // move wrist to UP position when the slide has finished moving
                robot.grip.setWrist(WristState.UP);
    }));

    public SequentialCommandGroup getDownFromBasketCommand = new SequentialCommandGroup(
        new InstantCommand(() -> robot.grip.setClaw(ClawState.OPEN)),
        new WaitUntilCommand(() -> robot.grip.hasClawFinished()),
        new InstantCommand(() -> robot.grip.setWrist(WristState.DOWN)),
        new WaitUntilCommand(() -> robot.grip.hasWristFinished()),
        new InstantCommand(() -> {
            robot.grip.setClaw(ClawState.CLOSED);
            robot.arm.setPivot(PivotState.MIDDLE);
            robot.arm.setSlide(SlideState.IN);
        }),
        new WaitUntilCommand(() -> robot.arm.slideIsFinished),
        new InstantCommand(() -> robot.arm.setPivot(PivotState.HORIZONTAL))
    );

    public InstantCommand intakeCommand = new InstantCommand(() -> {
        robot.arm.setPivot(PivotState.HORIZONTAL);
        robot.arm.setSlide(SlideState.SUBMERSIBLE);
        robot.grip.setClaw(ClawState.CLOSED);
        robot.grip.setWrist(WristState.DOWN);
    });

    public InstantCommand pickupCommand = new InstantCommand(() -> {
        robot.arm.setPivot(PivotState.DOWN);
        robot.arm.setSlide(SlideState.IN);
        robot.grip.setWrist(WristState.DOWN);
    });

    public InstantCommand highChamberReadyPos = new InstantCommand(() -> robot.arm.setPivot(PivotState.HIGHCHAMBER));

    public InstantCommand highChamberClipPos = new InstantCommand(() ->
                //robot.arm.movePivot(63.0);
                robot.arm.moveSlide(2.7)
            );

    public WaitUntilCommand waitOdo = new WaitUntilCommand(() -> !robot.odometry.isBusy());

//    public SequentialCommandGroup closeClaw = new SequentialCommandGroup(
//            new InstantCommand(() -> robot.grip.setClaw(ClawState.CLOSED)),
//            new WaitUntilCommand(() -> robot.grip.hasClawFinished())
//    );
}
