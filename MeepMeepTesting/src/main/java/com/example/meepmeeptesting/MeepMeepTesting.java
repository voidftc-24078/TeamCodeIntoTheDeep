package com.example.meepmeeptesting;

import static java.lang.Math.toRadians;

import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.acmerobotics.roadrunner.geometry.Vector2d;
import com.acmerobotics.roadrunner.trajectory.Trajectory;

import org.rowlandhall.meepmeep.MeepMeep;
import org.rowlandhall.meepmeep.roadrunner.DefaultBotBuilder;
import org.rowlandhall.meepmeep.roadrunner.entity.RoadRunnerBotEntity;
import org.rowlandhall.meepmeep.roadrunner.trajectorysequence.TrajectorySequence;

public class MeepMeepTesting {
    public static void main(String[] args) {
        MeepMeep meepMeep = new MeepMeep(800);

        Pose2d initPose=new Pose2d(12,62,toRadians(270));

        Pose2d backFacingBlueBasket;
        Pose2d inFrontOfFirstBlueSample;
        Pose2d inFrontOfHumanPlayer;
        Pose2d firstSpecimenPose;

        backFacingBlueBasket = new Pose2d(58, 56, toRadians(225));
        inFrontOfFirstBlueSample = new Pose2d(-48, 40, toRadians(270));
        inFrontOfHumanPlayer = new Pose2d(-52, 60, toRadians(90));
        firstSpecimenPose = new Pose2d(0, 40, toRadians(270));
        Vector2d firstSamplePos = new Vector2d(50, 34.25);
        Vector2d secondSamplePos = new Vector2d(
                firstSamplePos.getX()+12,
                firstSamplePos.getY()
        );
        Vector2d chamberPos = new Vector2d(0,30);
        RoadRunnerBotEntity myBot = new DefaultBotBuilder(meepMeep)
                // Set bot constraints: maxVel, maxAccel, maxAngVel, maxAngAccel, track width
                .setConstraints(98.7894836, 98.7894836, Math.toRadians(180), Math.toRadians(180), 12.22)
                .followTrajectorySequence(drive -> drive.trajectorySequenceBuilder(initPose)
                        .splineTo(chamberPos,toRadians(270))
                        // get first sample
                        .strafeTo(new Vector2d(firstSamplePos.getX(), 40))
                        .strafeTo(firstSamplePos)
                        // goto high basket
                        .lineToSplineHeading(backFacingBlueBasket)
                        // get another sample
                        .lineToSplineHeading(new Pose2d(
                                secondSamplePos.getX(),
                                backFacingBlueBasket.getY(),
                                Math.toRadians(270)
                        ))
                        .lineToConstantHeading(secondSamplePos)
                        .lineToSplineHeading(backFacingBlueBasket)
                        .waitSeconds(2)
//                        .lineToSplineHeading(new Pose2d(50,12,Math.toRadians(0)))
//                        .forward(5)
//                        .strafeLeft(40)
//        goToFirstBlueSample = robot.odometry.trajectoryBuilder(backFacingBlueBasket)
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
                        // park
                        .lineToSplineHeading(new Pose2d(50,12,Math.toRadians(0)))
                        .back(25)
                        .build());

        meepMeep.setBackground(MeepMeep.Background.FIELD_INTOTHEDEEP_JUICE_DARK)
                .setDarkMode(true)
                .setBackgroundAlpha(0.95f)
                .addEntity(myBot)
                .start();
    }
}