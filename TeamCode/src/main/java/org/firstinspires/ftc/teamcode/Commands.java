package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.trajectory.Trajectory;
import com.arcrobotics.ftclib.command.CommandBase;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.ParallelCommandGroup;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.command.WaitCommand;
import com.arcrobotics.ftclib.command.WaitUntilCommand;
import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.states.ClawState;
import org.firstinspires.ftc.teamcode.states.PivotState;
import org.firstinspires.ftc.teamcode.states.SlideState;
import org.firstinspires.ftc.teamcode.states.WristState;
import org.firstinspires.ftc.teamcode.subsystems.Arm;
import org.firstinspires.ftc.teamcode.trajectorysequence.TrajectorySequence;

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
        robot.grip.setWrist(WristState.DOWN);
        robot.grip.setClaw(ClawState.CLOSED);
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
            }),
            new WaitUntilCommand(()-> robot.grip.hasWristFinished())

    );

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
        new InstantCommand(() -> robot.arm.setPivot(PivotState.HORIZONTAL)),
//        new InstantCommand(() -> robot.arm.setPivot(PivotState.DOWN)),
        new WaitUntilCommand(() -> robot.arm.pivotIsFinished)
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
public SequentialCommandGroup getDown = new SequentialCommandGroup(
        new InstantCommand(() -> robot.grip.setWrist(WristState.DOWN)),
        new WaitUntilCommand(() -> robot.grip.hasWristFinished()),
        new InstantCommand(() -> {
            robot.grip.setClaw(ClawState.CLOSED);
            robot.arm.setPivot(PivotState.MIDDLE);
            robot.arm.setSlide(SlideState.IN);
        }),
        new WaitUntilCommand(() -> robot.arm.slideIsFinished),
        new InstantCommand(() -> robot.arm.pivotSetpoint= Arm.pivotDownPosition+2.0),
        new WaitUntilCommand(()-> robot.arm.pivotPosition<=Arm.pivotHorizontalPosition)
);

    public SequentialCommandGroup prepPickup = new SequentialCommandGroup(
            new InstantCommand(() -> robot.grip.setWrist(WristState.DOWN)),
            new ParallelCommandGroup(
                new SequentialCommandGroup(
                        new InstantCommand(() -> robot.grip.setClaw(ClawState.OPEN)),
                        new WaitUntilCommand(() -> robot.grip.hasClawFinished())
                ),
                new SequentialCommandGroup(
                    new InstantCommand(()-> robot.arm.moveSlide(2.5)),
                    new WaitCommand(500)
                )
            )
    );

    public SequentialCommandGroup closeClaw = new SequentialCommandGroup(
            new InstantCommand(() -> robot.grip.setClaw(ClawState.CLOSED)),
            new WaitUntilCommand(() -> robot.grip.hasClawFinished())
    );

    public SequentialCommandGroup openClaw = new SequentialCommandGroup(
            new InstantCommand(() -> robot.grip.setClaw(ClawState.OPEN)),
            new WaitUntilCommand(() -> robot.grip.hasClawFinished())
    );

    public SequentialCommandGroup readyHangSpecimen = new SequentialCommandGroup(
            new InstantCommand(() -> {
                robot.arm.movePivot(79);
                robot.arm.moveSlide(14.1322);
                robot.grip.setWrist(WristState.DOWN);
                robot.grip.setClaw(ClawState.CLOSED);
            }),
            new WaitUntilCommand(() -> isBusy(robot))
    );

    public SequentialCommandGroup hangSpecimen = new SequentialCommandGroup(
            new InstantCommand(() -> robot.arm.movePivot(100)),
            new WaitUntilCommand(() -> robot.arm.pivotIsFinished),
            new InstantCommand(() -> robot.grip.setClaw(ClawState.OPEN)),
            new WaitUntilCommand(() -> robot.grip.hasClawFinished())
    );

    public static class FollowTrajectorySequence extends CommandBase {
        public final TrajectorySequence trajectorySequence;
        private Jeffery robot = Jeffery.getInstance();

        public FollowTrajectorySequence(TrajectorySequence trajectorySequence) {
            this.trajectorySequence = trajectorySequence;
        }

        @Override
        public void initialize() {
            robot.odometry.followTrajectorySequenceAsync(trajectorySequence);
        }

        @Override
        public void execute(){
            robot.odometry.update();
        }

        @Override
        public boolean isFinished(){
            return !robot.odometry.isBusy();
        }

    }

    public static class FollowTrajectory extends CommandBase {
        public final Trajectory trajectory;
        private Jeffery robot = Jeffery.getInstance();

        public FollowTrajectory(Trajectory trajectory) {
            this.trajectory = trajectory;
        }

        @Override
        public void initialize() {
            robot.odometry.followTrajectoryAsync(trajectory);
        }

        @Override
        public void execute(){
            robot.odometry.update();
        }

        @Override
        public boolean isFinished(){
            return !robot.odometry.isBusy();
        }

    }
}
