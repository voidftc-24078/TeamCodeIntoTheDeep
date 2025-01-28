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

        Pose2d initPose=new Pose2d(36,62,toRadians(270));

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
        RoadRunnerBotEntity myBot = new DefaultBotBuilder(meepMeep)
                // Set bot constraints: maxVel, maxAccel, maxAngVel, maxAngAccel, track width
                .setConstraints(98.7894836, 98.7894836, Math.toRadians(180), Math.toRadians(180), 12.22)
                .followTrajectorySequence(drive -> drive.trajectorySequenceBuilder(initPose)
                        .lineToConstantHeading(new Vector2d(initPose.getX(), -32))
                        .splineTo(new Vector2d(-16, -50), Math.toRadians(180))
                        .splineTo(new Vector2d(-36, -40), Math.toRadians(90))
                        .forward(65)
                        .splineToConstantHeading(new Vector2d(0, 56), Math.toRadians(0))
                        .back(25)
                // get first sample
//                .strafeTo(new Vector2d(56, initPose.getY()-2))
//                .strafeRight(8)
//                .strafeTo(aboveFirstSamplePos)
//                .strafeTo(firstSamplePos)
//                // goto high basket
//                .lineToSplineHeading(backFacingBasket)
//                // get another sample
//                .lineToSplineHeading(new Pose2d(
//                        secondSamplePos.getX(),
//                        backFacingBasket.getY()-5,
//                        forwardDir
//                ))
//                .lineToConstantHeading(secondSamplePos)
//                        .lineToSplineHeading(backFacingBasket)
////                        .lineToSplineHeading(new Pose2d(50,12,Math.toRadians(0)))
////                        .forward(5)
////                        .strafeLeft(40)
////        goToFirstBlueSample = robot.odometry.trajectoryBuilder(backFacingBasket)
////                // get first blue sample
////                .lineToSplineHeading(inFrontOfFirstBlueSample)
////                .build();
////
////        giveSampleToHumanPlayer = robot.odometry.trajectorySequenceBuilder(new Pose2d(
////                inFrontOfFirstBlueSample.getX(),
////                inFrontOfFirstBlueSample.getY()-2,
////                inFrontOfFirstBlueSample.getHeading()))
////                // give to human player
////                .lineToSplineHeading(inFrontOfHumanPlayer)
////                .back(15)
////                .build();
////        getSpecimenFromHumanPlayer = robot.odometry.trajectoryBuilder(new Pose2d(
////                inFrontOfHumanPlayer.getX(),
////                inFrontOfHumanPlayer.getY()-15,
////                inFrontOfHumanPlayer.getHeading()
////                ))
////                // get specimen
////                .forward(15)
////                .build();
////        hangSpecimen = robot.odometry.trajectorySequenceBuilder(inFrontOfHumanPlayer)
////                // hang specimen
////                .lineToSplineHeading(firstSpecimenPose)
////                .forward(5)
////                .back(5)
//
////                .lineToSplineHeading(new Pose2d(-58,40,Math.toRadians(270)))
////
////                .lineToSplineHeading(new Pose2d(-52,55,Math.toRadians(90)))
////                .back(15)
////                .forward(15)
////                .lineToSplineHeading(new Pose2d(-2,40,Math.toRadians(270)))
////                .forward(5)
////                .back(5)
////                .build();
//                // park
//                        .lineToSplineHeading(new Pose2d(backFacingBasket.getX()-5, backFacingBasket.getY()+5, toRadians(270)))
//                        .strafeTo(new Vector2d(-52,backFacingBasket.getY()+5))

                        .build());


        meepMeep.setBackground(MeepMeep.Background.FIELD_INTOTHEDEEP_JUICE_DARK)
                .setDarkMode(true)
                .setBackgroundAlpha(0.95f)
                .addEntity(myBot)
                .start();
    }
}