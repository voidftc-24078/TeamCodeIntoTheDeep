package org.firstinspires.ftc.teamcode.opmodes;

import static java.lang.Math.toRadians;

import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.acmerobotics.roadrunner.geometry.Vector2d;
import com.acmerobotics.roadrunner.trajectory.Trajectory;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.RunCommand;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.command.WaitCommand;
import com.arcrobotics.ftclib.command.WaitUntilCommand;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Commands;
import org.firstinspires.ftc.teamcode.states.Alliance;
import org.firstinspires.ftc.teamcode.states.ClawState;
import org.firstinspires.ftc.teamcode.states.PivotState;
import org.firstinspires.ftc.teamcode.states.Side;
import org.firstinspires.ftc.teamcode.states.SlideState;
import org.firstinspires.ftc.teamcode.states.WristState;
import org.firstinspires.ftc.teamcode.subsystems.Arm;
import org.firstinspires.ftc.teamcode.trajectorysequence.TrajectorySequence;

@Autonomous(name = "AutoBlue")
public class AutoBlue extends BaseOpMode {
    public double initHeading;
    public Pose2d initPose;
    Commands commands;
    @Override
    public void initialize() {
        autonomous=true;
        alliance=Alliance.BLUE;
        side=Side.LEFT;
        commands = new Commands(robot,driver,slideAdjustSpeed);
        commandScheduler.schedule(commands.initCommand);
        if(autonomous==true) {
            switch (alliance) {
                case BLUE:
                    initHeading=toRadians(270);
                    switch (side) {
                        case LEFT:
                            initPose=new Pose2d(36,62,initHeading);
                            break;
                        case RIGHT:
                            initPose=new Pose2d(-36,62,initHeading);
                            break;
                    }
                    break;
//                case RED:
//                    initHeading=toRadians(90);
//                    switch (side) {
//                        case LEFT:
//                            initPose=new Pose2d(57.5,36,initHeading);
//                            break;
//                        case RIGHT:
//                            initPose=new Pose2d(57.5,-36,initHeading);
//                            break;
//                    }
//                    break;
            }
            robot.odometry.setPoseEstimate(initPose);
        }
    }

    Pose2d backFacingBlueBasket;
    Pose2d inFrontOfFirstBlueSample;
    Pose2d inFrontOfHumanPlayer;
    Pose2d firstSpecimenPose;
    Trajectory getFristSample;
    TrajectorySequence toHighBasket;
    Trajectory getNextSample;
    Trajectory goToFirstBlueSample;
    TrajectorySequence giveSampleToHumanPlayer;
    Trajectory getSpecimenFromHumanPlayer;
    TrajectorySequence hangSpecimen;
    TrajectorySequence park;

    @Override
    public void start() {
        commands = new Commands(robot,driver,slideAdjustSpeed);
        backFacingBlueBasket = new Pose2d(58, 56, toRadians(225));
        inFrontOfFirstBlueSample = new Pose2d(-48, 40, toRadians(270));
        inFrontOfHumanPlayer = new Pose2d(-52, 60, toRadians(90));
        firstSpecimenPose = new Pose2d(0, 40, toRadians(270));
        Vector2d firstSamplePos = new Vector2d(50, 40);
        getFristSample = robot.odometry.trajectoryBuilder(initPose)
                // get first sample
                .splineTo(firstSamplePos, Math.toRadians(270))
                .build();
        toHighBasket = robot.odometry.trajectorySequenceBuilder(new Pose2d(firstSamplePos, Math.toRadians(270)))
                // goto high basket
                .lineToSplineHeading(backFacingBlueBasket)
                .build();
        getNextSample = robot.odometry.trajectoryBuilder(backFacingBlueBasket)
                // get another sample
                .lineToSplineHeading(new Pose2d(
                        firstSamplePos.getX()+15,
                        firstSamplePos.getY(),
                        Math.toRadians(270)
                ))
                .build();
//                        .lineToSplineHeading(new Pose2d(50,12,Math.toRadians(0)))
//                        .forward(5)
//                        .strafeLeft(40)
        goToFirstBlueSample = robot.odometry.trajectoryBuilder(backFacingBlueBasket)
                // get first blue sample
                .lineToSplineHeading(inFrontOfFirstBlueSample)
                .build();

        giveSampleToHumanPlayer = robot.odometry.trajectorySequenceBuilder(new Pose2d(
                inFrontOfFirstBlueSample.getX(),
                inFrontOfFirstBlueSample.getY()-2,
                inFrontOfFirstBlueSample.getHeading()))
                // give to human player
                .lineToSplineHeading(inFrontOfHumanPlayer)
                .back(15)
                .build();
        getSpecimenFromHumanPlayer = robot.odometry.trajectoryBuilder(new Pose2d(
                inFrontOfHumanPlayer.getX(),
                inFrontOfHumanPlayer.getY()-15,
                inFrontOfHumanPlayer.getHeading()
                ))
                // get specimen
                .forward(15)
                .build();
        hangSpecimen = robot.odometry.trajectorySequenceBuilder(inFrontOfHumanPlayer)
                // hang specimen
                .lineToSplineHeading(firstSpecimenPose)
                .forward(5)
                .back(5)

//                .lineToSplineHeading(new Pose2d(-58,40,Math.toRadians(270)))
//
//                .lineToSplineHeading(new Pose2d(-52,55,Math.toRadians(90)))
//                .back(15)
//                .forward(15)
//                .lineToSplineHeading(new Pose2d(-2,40,Math.toRadians(270)))
//                .forward(5)
//                .back(5)
                .build();
        park = robot.odometry.trajectorySequenceBuilder(firstSpecimenPose)
                // park
                .splineTo(new Vector2d(50, 40), Math.toRadians(0))
                .splineToConstantHeading(new Vector2d(55, 10), Math.toRadians(0))
                .forward(25)
                .build();

        SequentialCommandGroup getDown = new SequentialCommandGroup(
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
                new InstantCommand(() -> robot.arm.pivotSetpoint=Arm.pivotDownPosition+2.0),
                new WaitUntilCommand(() -> robot.arm.pivotIsFinished)
        );

        SequentialCommandGroup pickupSample = new SequentialCommandGroup(
                new InstantCommand(() -> robot.grip.setWrist(WristState.DOWN)),
                new WaitCommand(500),
                new InstantCommand(() -> robot.grip.setClaw(ClawState.CLOSED)),
                new WaitUntilCommand(() -> robot.grip.hasClawFinished())
        );

        SequentialCommandGroup cycle = new SequentialCommandGroup(
                commands.goHighBasket,
                new WaitCommand(1000),
                getDown
        );

        SequentialCommandGroup seq = new SequentialCommandGroup(
                new InstantCommand(() -> robot.grip.setClaw(ClawState.OPEN)),
                new InstantCommand(() -> robot.odometry.followTrajectory(getFristSample)),
                new WaitUntilCommand(() -> !robot.odometry.isBusy()),
                pickupSample,
                new InstantCommand(() -> robot.odometry.followTrajectorySequence(toHighBasket)),
                new WaitUntilCommand(() -> !robot.odometry.isBusy()),
                cycle,
                new InstantCommand(() -> robot.grip.setClaw(ClawState.OPEN)),
                new InstantCommand(() -> robot.odometry.followTrajectory(getNextSample)),
                new WaitUntilCommand(() -> !robot.odometry.isBusy()),
                new InstantCommand(() ->  robot.grip.setClaw(ClawState.CLOSED)),
                new WaitUntilCommand(() -> robot.grip.hasClawFinished()),
                new InstantCommand(() -> robot.odometry.followTrajectorySequence(toHighBasket)),
                new WaitUntilCommand(() -> !robot.odometry.isBusy()),
                cycle,
                new InstantCommand(() -> robot.grip.setWrist(WristState.DRIVE)),
                new InstantCommand(() -> robot.grip.setClaw(ClawState.OPEN)),
                new InstantCommand(() -> robot.odometry.followTrajectory(goToFirstBlueSample)),
                new WaitCommand(2000),
                new InstantCommand(() -> robot.grip.setWrist(WristState.DOWN)),
                new WaitUntilCommand(() -> !robot.odometry.isBusy()),
                pickupSample,
                new RunCommand(() -> robot.odometry.followTrajectorySequence(giveSampleToHumanPlayer)),
                new InstantCommand(() -> robot.grip.setClaw(ClawState.OPEN)),
                new WaitUntilCommand(() -> robot.grip.hasClawFinished()),
                new InstantCommand(() -> robot.odometry.followTrajectory(robot.odometry.trajectoryBuilder(inFrontOfHumanPlayer).back(15).build())),
                new WaitUntilCommand(() -> !robot.odometry.isBusy()),
                new WaitCommand(5000),
                new InstantCommand(() -> robot.odometry.followTrajectory(getSpecimenFromHumanPlayer)),
                new WaitUntilCommand(() -> !robot.odometry.isBusy()),
                new InstantCommand(() -> robot.grip.setClaw(ClawState.CLOSED)),
                new WaitUntilCommand(() -> robot.grip.hasClawFinished()),
                new InstantCommand(() -> robot.odometry.followTrajectorySequence(hangSpecimen)),
                new WaitUntilCommand(() -> !robot.odometry.isBusy()),
                new InstantCommand(() -> robot.odometry.followTrajectorySequence(park)),
                new WaitUntilCommand(() -> !robot.odometry.isBusy())
        );

        commandScheduler.schedule(seq);
    }

    @Override
    public void periodic() {
        Pose2d poseEstimate = robot.odometry.getPoseEstimate();
        telemetry.addData("x", poseEstimate.getX());
        telemetry.addData("y", poseEstimate.getY());
        telemetry.addData("heading", poseEstimate.getHeading());
    }
}
