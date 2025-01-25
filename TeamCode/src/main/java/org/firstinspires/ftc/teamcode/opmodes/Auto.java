package org.firstinspires.ftc.teamcode.opmodes;

import static java.lang.Math.toRadians;

import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.acmerobotics.roadrunner.geometry.Vector2d;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.ParallelCommandGroup;
import com.arcrobotics.ftclib.command.RepeatCommand;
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
//        robot.grip.setClaw(ClawState.CLOSED);

//        if(autonomous==true) {
//            switch (alliance) {
//                case BLUE:
//                    initHeading=toRadians(270);
//                    switch (side) {
//                        case LEFT:
//                            initPose=new Pose2d(36,62,initHeading);
//                            break;
//                        case RIGHT:
//                            initPose=new Pose2d(-36,62,initHeading);
//                            break;
//                    }
//                    break;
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
//            }
        if (side == Side.LEFT){
            initPose=new Pose2d(36,62,toRadians(270));
        }
        else {
            initPose=new Pose2d(-12,62,toRadians(270));
        }

            robot.odometry.setPoseEstimate(initPose);
//        }
    }

    @Override
    public void start() {
        commands = new Commands(robot,driver,slideAdjustSpeed);
        commandScheduler.schedule(commands.initCommand);

        Pose2d backFacingBasket = new Pose2d(57, 55, toRadians(225));
        Vector2d firstSamplePos = new Vector2d(50, 34.5);
        Vector2d secondSamplePos = new Vector2d(
                firstSamplePos.getX()+12,
                firstSamplePos.getY()
        );
        Vector2d chamberPos = new Vector2d(0,30);
        Vector2d aboveFirstSamplePos = new Vector2d(firstSamplePos.getX(), 40);
        Pose2d infrontOfParkPose = new Pose2d(55,11,Math.toRadians(0));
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
               .strafeTo(aboveFirstSamplePos)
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
                .setAccelConstraint(Odometry.getAccelerationConstraint(70.0))
                .lineToConstantHeading(secondSamplePos)
                .resetAccelConstraint()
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
                .lineToSplineHeading(infrontOfParkPose)
                .back(25)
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
//                new InstantCommand(() -> robot.grip.setClaw(ClawState.CLOSED)),
//                commands.highChamberReadyPos,
//                new InstantCommand(() -> robot.odometry.followTrajectorySequence(goToChamber)),
//                new WaitUntilCommand(() -> !robot.odometry.isBusy() && robot.arm.pivotIsFinished),
//                commands.highChamberClipPos,
//                new WaitUntilCommand(() -> robot.arm.slideIsFinished),
//                new InstantCommand(() -> robot.odometry.followTrajectory(robot.odometry.trajectoryBuilder(new Pose2d(chamberPos,toRadians(270))).back(15).build())),
                new InstantCommand(() -> robot.odometry.followTrajectorySequence(getFirstSample)),
//                new InstantCommand(() -> robot.grip.setClaw(ClawState.OPEN)),
//                new InstantCommand(() -> robot.grip.setWrist(WristState.DRIVE)),
                new WaitUntilCommand(() -> !robot.odometry.isBusy()),
                pickupSample,
                new InstantCommand(() -> robot.grip.setClaw(ClawState.CLOSED)),
                new WaitUntilCommand(() -> robot.grip.hasClawFinished()),
                new InstantCommand(() -> robot.odometry.followTrajectorySequence(toHighBasket)),
                new WaitUntilCommand(() -> !robot.odometry.isBusy()),
                cycle,
                new InstantCommand(() -> robot.grip.setClaw(ClawState.OPEN)),
                new InstantCommand(() -> robot.odometry.followTrajectorySequence(getNextSample)),
                new WaitUntilCommand(() -> !robot.odometry.isBusy()),
                new InstantCommand(() ->  robot.grip.setClaw(ClawState.CLOSED)),
                new WaitUntilCommand(() -> robot.grip.hasClawFinished()),
                new InstantCommand(() -> robot.odometry.followTrajectorySequence(toHighBasket)),
                new WaitUntilCommand(() -> !robot.odometry.isBusy()),
                cycle,
                new InstantCommand(() -> robot.grip.setWrist(WristState.UP)),
                new InstantCommand(() -> robot.grip.setClaw(ClawState.CLOSED)),
                new InstantCommand(()-> robot.odometry.followTrajectorySequence(
                    robot.odometry.trajectorySequenceBuilder(backFacingBasket)
                            .setAccelConstraint(Odometry.getAccelerationConstraint(120))
                            .lineToSplineHeading(new Pose2d(backFacingBasket.getX()-5, backFacingBasket.getY()-5, toRadians(270)))
                            .resetAccelConstraint()
                            .strafeTo(new Vector2d(-52,62))
                            .build()))
//                new InstantCommand(() -> robot.odometry.followTrajectory(goToFirstBlueSample)),
//                new WaitCommand(2000),
//                new InstantCommand(() -> robot.grip.setWrist(WristState.DOWN)),
//                new WaitUntilCommand(() -> !robot.odometry.isBusy()),
//                pickupSample,
//                new RunCommand(() -> robot.odometry.followTrajectorySequence(giveSampleToHumanPlayer)),
//                new InstantCommand(() -> robot.grip.setClaw(ClawState.OPEN)),
//                new WaitUntilCommand(() -> robot.grip.hasClawFinished()),
//                new InstantCommand(() -> robot.odometry.followTrajectory(robot.odometry.trajectoryBuilder(inFrontOfHumanPlayer).back(15).build())),
//                new WaitUntilCommand(() -> !robot.odometry.isBusy()),
//                new WaitCommand(5000),
//                new InstantCommand(() -> robot.odometry.followTrajectory(getSpecimenFromHumanPlayer)),
//                new WaitUntilCommand(() -> !robot.odometry.isBusy()),
//                new InstantCommand(() -> robot.grip.setClaw(ClawState.CLOSED)),
//                new WaitUntilCommand(() -> robot.grip.hasClawFinished()),
//                new InstantCommand(() -> robot.odometry.followTrajectorySequence(hangSpecimen)),
//                new WaitUntilCommand(() -> !robot.odometry.isBusy()),
                //new InstantCommand(() -> robot.arm.setPivot(PivotState.DEPOSITBACK)),
//                new ParallelCommandGroup(
////                        new RepeatCommand(()->  new InstantCommand(()-> {robot.arm.loop();})),
//                        new RunCommand(() -> robot.odometry.followTrajectorySequence(park))
//                ),
//                new WaitUntilCommand(() -> !robot.odometry.isBusy() && robot.arm.pivotIsFinished)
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

