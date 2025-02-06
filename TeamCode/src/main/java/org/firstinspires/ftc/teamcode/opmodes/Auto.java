package org.firstinspires.ftc.teamcode.opmodes;

import static java.lang.Math.toRadians;

import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.acmerobotics.roadrunner.geometry.Vector2d;
import com.arcrobotics.ftclib.command.CommandBase;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.ParallelCommandGroup;
import com.arcrobotics.ftclib.command.RepeatCommand;
import com.arcrobotics.ftclib.command.RunCommand;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.command.WaitCommand;
import com.arcrobotics.ftclib.command.WaitUntilCommand;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Commands;
import org.firstinspires.ftc.teamcode.drive.DriveConstants;
import org.firstinspires.ftc.teamcode.states.Alliance;
import org.firstinspires.ftc.teamcode.states.ClawState;
import org.firstinspires.ftc.teamcode.states.PivotState;
import org.firstinspires.ftc.teamcode.states.Side;
import org.firstinspires.ftc.teamcode.states.SlideState;
import org.firstinspires.ftc.teamcode.states.WristState;
import org.firstinspires.ftc.teamcode.subsystems.Arm;
import org.firstinspires.ftc.teamcode.subsystems.Odometry;
import org.firstinspires.ftc.teamcode.trajectorysequence.TrajectorySequence;

public class Auto extends BaseOpMode {
    public double initHeading;
    public Pose2d initPose;
    Commands commands;
    Alliance alliance;
    Side side;
    public Auto (
            Alliance Alliance,
            Side Side
    ){
        alliance = Alliance;
        side = Side;
    }
    @Override
    public void initialize() {
        autonomous=true;
        commands = new Commands(robot,driver,slideAdjustSpeed);
        if (side == Side.LEFT){
            initPose=new Pose2d(35.5,60,toRadians(270));
        }
        else {
            initPose=new Pose2d(-12,60,toRadians(270));
        }

            robot.odometry.setPoseEstimate(initPose);
//        }
    }

    @Override
    public void start() {
        commands = new Commands(robot,driver,slideAdjustSpeed);
        commandScheduler.schedule(commands.initCommand);

        Pose2d backFacingBasket = new Pose2d(52, 52, toRadians(225));
        Vector2d firstSamplePos = new Vector2d(50, 34.5);
        Vector2d secondSamplePos = new Vector2d(
                firstSamplePos.getX()+9.5,
                firstSamplePos.getY()-3.5
        );
        Vector2d chamberPos = new Vector2d(0,32);
        Vector2d aboveFirstSamplePos = new Vector2d(firstSamplePos.getX(), 40);
        Pose2d infrontOfParkPose = new Pose2d(55,8,Math.toRadians(0));
        double forwardDir = toRadians(270);
        //        TrajectorySequence goToChamber = robot.odometry.trajectorySequenceBuilder(initPose)
//                .setAccelConstraint(Odometry.getAccelerationConstraint(40.0))
//                .splineTo(chamberPos,forwardDir)
//                .build();
        TrajectorySequence getFirstSampleSpline = robot.odometry.trajectorySequenceBuilder(initPose)
                .splineTo(firstSamplePos,forwardDir)
                .build();
        TrajectorySequence getFirstSample = robot.odometry.trajectorySequenceBuilder(initPose)
                // get first sample
                .setAccelConstraint(Odometry.getAccelerationConstraint(50.0))
                .strafeTo(new Vector2d(56, initPose.getY()-2))
                .resetAccelConstraint()
                .strafeRight(8)
                .strafeTo(firstSamplePos)
                .build();
        TrajectorySequence toHighBasket = robot.odometry.trajectorySequenceBuilder(new Pose2d(firstSamplePos, forwardDir))
                // goto high basket
                .lineToSplineHeading(backFacingBasket)
                .build();
        TrajectorySequence getNextSample = robot.odometry.trajectorySequenceBuilder(backFacingBasket)
                // get another sample
                .lineToSplineHeading(new Pose2d(
                        secondSamplePos.getX(),
                        backFacingBasket.getY()-5,
                        forwardDir
                ))
                .setAccelConstraint(Odometry.getAccelerationConstraint(22.0))
                .setVelConstraint(Odometry.getVelocityConstraint(20.0, DriveConstants.MAX_ANG_VEL, DriveConstants.TRACK_WIDTH))
                .lineToConstantHeading(secondSamplePos)
                .resetConstraints()
                .build();
//                        .lineToSplineHeading(new Pose2d(50,12,Math.toRadians(0)))
//                        .forward(5)
//                        .strafeLeft(40)
//        goToFirstBlueSample = robot.odometry.trajectoryBuilder(backFacingBasket)
//                // get first blue sample
//                .lineToSplineHeading(inFrontOfFirstBlueSample)
//                .build();
//
//        giveSampleToHumanPlayer = robot.odometry.trajectorySequenceBuilder(new Pose2d(
//                inFrontOfFirstBlueSample.getX(),
//                inFrontOfFirstBlueSample.getY()-2,
//                inFrontOfFirstBlueSample.getHeading()))
//                // give to human player
//                .lineToSplineHeading(inFrontOfHumanPlayer)
//                .back(15)
//                .build();
//        getSpecimenFromHumanPlayer = robot.odometry.trajectoryBuilder(new Pose2d(
//                inFrontOfHumanPlayer.getX(),
//                inFrontOfHumanPlayer.getY()-15,
//                inFrontOfHumanPlayer.getHeading()
//                ))
//                // get specimen
//                .forward(15)
//                .build();
//        hangSpecimen = robot.odometry.trajectorySequenceBuilder(inFrontOfHumanPlayer)
//                // hang specimen
//                .lineToSplineHeading(firstSpecimenPose)
//                .forward(5)
//                .back(5)

        //                .lineToSplineHeading(new Pose2d(-58,40,Math.toRadians(270)))
//
//                .lineToSplineHeading(new Pose2d(-52,55,Math.toRadians(90)))
//                .back(15)
//                .forward(15)
//                .lineToSplineHeading(new Pose2d(-2,40,Math.toRadians(270)))
//                .forward(5)
//                .back(5)
//                .build();
        TrajectorySequence park = robot.odometry.trajectorySequenceBuilder(backFacingBasket)
                // park
                .setAccelConstraint(Odometry.getAccelerationConstraint(22.0))
                .setVelConstraint(Odometry.getVelocityConstraint(50.0, DriveConstants.MAX_ANG_VEL, DriveConstants.TRACK_WIDTH))
                .lineToSplineHeading(infrontOfParkPose)
                .resetConstraints()
                .back(32)
                .build();

        ParallelCommandGroup highBasket = new ParallelCommandGroup(
                commands.goHighBasket,
                new Commands.FollowTrajectorySequence(toHighBasket)
        );

        SequentialCommandGroup seq = new SequentialCommandGroup(
                new ParallelCommandGroup(
                        new Commands.FollowTrajectorySequence(getFirstSample),
                        commands.prepPickup
                ),
                commands.closeClaw,
                highBasket,
//                new WaitCommand(1000),
                commands.openClaw,
                new ParallelCommandGroup(
                        new SequentialCommandGroup(
                                new InstantCommand(() -> robot.grip.setWrist(WristState.DOWN)),
                                new WaitUntilCommand(() -> robot.grip.hasWristFinished()),
                                new InstantCommand(() -> {
                                    robot.grip.setClaw(ClawState.CLOSED);
                                    robot.arm.setPivot(PivotState.MIDDLE);
                                    robot.arm.setSlide(SlideState.IN);
                                }),
                                new WaitUntilCommand(() -> robot.arm.slideIsFinished),
                                new InstantCommand(() -> robot.arm.setPivot(PivotState.DOWN)),
                                new WaitUntilCommand(()-> robot.arm.pivotPosition<=Arm.pivotHorizontalPosition+5.0),
                                new InstantCommand(()-> robot.grip.setClaw(ClawState.OPEN)),
                                new WaitUntilCommand(() -> robot.arm.pivotIsFinished)
                        ),
                        new Commands.FollowTrajectorySequence(getNextSample)
                ),
                commands.closeClaw,
                highBasket,
//                commands.openClaw,
                commands.openClaw,
                new ParallelCommandGroup(
                        new SequentialCommandGroup(
                            new InstantCommand(() -> robot.grip.setWrist(WristState.DOWN)),
                            new WaitUntilCommand(() -> robot.grip.hasWristFinished()),
                            new InstantCommand(() -> {
                                robot.grip.setClaw(ClawState.CLOSED);
                                robot.arm.setPivot(PivotState.MIDDLE);
                                robot.arm.setSlide(SlideState.IN);
                            }),
                            new WaitUntilCommand(() -> robot.arm.slideIsFinished)
                        ),
                        new Commands.FollowTrajectorySequence(park)
                ),
                new InstantCommand(() -> robot.arm.movePivot(Arm.pivotUpPosition -2.0))

//                commands.openClaw,
//                new InstantCommand(() -> robot.odometry.followTrajectory(goToFirstBlueSample)),
//                new WaitCommand(2000),
//                new InstantCommand(() -> robot.grip.setWrist(WristState.DOWN)),
//                commands.waitOdo,
//                closeClaw,
//                new RunCommand(() -> robot.odometry.followTrajectorySequence(giveSampleToHumanPlayer)),
//                new InstantCommand(() -> robot.grip.setClaw(ClawState.OPEN)),
//                new WaitUntilCommand(() -> robot.grip.hasClawFinished()),
//                new InstantCommand(() -> robot.odometry.followTrajectory(robot.odometry.trajectoryBuilder(inFrontOfHumanPlayer).back(15).build())),
//                commands.waitOdo,
//                new WaitCommand(5000),
//                new InstantCommand(() -> robot.odometry.followTrajectory(getSpecimenFromHumanPlayer)),
//                commands.waitOdo,
//                new InstantCommand(() -> robot.grip.setClaw(ClawState.CLOSED)),
//                new WaitUntilCommand(() -> robot.grip.hasClawFinished()),
//                new InstantCommand(() -> robot.odometry.followTrajectorySequence(hangSpecimen)),
//                commands.waitOdo,
//                new InstantCommand(() -> robot.arm.setPivot(PivotState.DEPOSITBACK)),
//                new WaitUntilCommand(() -> robot.arm.pivotIsFinished)
        );

        telemetry.addLine("hello!!");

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

