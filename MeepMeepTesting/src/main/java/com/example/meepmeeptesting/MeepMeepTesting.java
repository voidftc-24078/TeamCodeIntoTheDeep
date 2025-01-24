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

        Pose2d initPose=new Pose2d(36,62,Math.toRadians(270));

        Pose2d backFacingBlueBasket;
        Pose2d inFrontOfFirstBlueSample;
        Pose2d inFrontOfHumanPlayer;
        Pose2d firstSpecimenPose;
        TrajectorySequence getFristSample;
        TrajectorySequence toHighBasket;
        TrajectorySequence getNextSample;
        TrajectorySequence goToFirstBlueSample;
        TrajectorySequence giveSampleToHumanPlayer;
        TrajectorySequence getSpecimenFromHumanPlayer;
        TrajectorySequence hangSpecimen;
        TrajectorySequence park;

        backFacingBlueBasket = new Pose2d(58, 56, toRadians(225));
        inFrontOfFirstBlueSample = new Pose2d(-48, 40, toRadians(270));
        inFrontOfHumanPlayer = new Pose2d(-52, 55, toRadians(90));
        firstSpecimenPose = new Pose2d(0, 40, toRadians(270));
        Vector2d firstSamplePos = new Vector2d(50, 40);
        RoadRunnerBotEntity myBot = new DefaultBotBuilder(meepMeep)
                // Set bot constraints: maxVel, maxAccel, maxAngVel, maxAngAccel, track width
                .setConstraints(98.7894836, 98.7894836, Math.toRadians(180), Math.toRadians(180), 12.22)
                .followTrajectorySequence(drive -> drive.trajectorySequenceBuilder(initPose)
                // get first sample
                .splineTo(firstSamplePos, Math.toRadians(270))
                // goto high basket
                .lineToSplineHeading(backFacingBlueBasket)
                // get another sample
                .lineToSplineHeading(new Pose2d(
                        firstSamplePos.getX()+10,
                        firstSamplePos.getY(),
                        Math.toRadians(270)
                ))
                        .lineToSplineHeading(backFacingBlueBasket)
//                        .lineToSplineHeading(new Pose2d(50,12,Math.toRadians(0)))
//                        .forward(5)
//                        .strafeLeft(40)
                // get first blue sample
                .lineToSplineHeading(inFrontOfFirstBlueSample)
                // give to human player
                .lineToSplineHeading(inFrontOfHumanPlayer)
                .back(15)
                // get specimen
                .forward(15)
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
                // park
                .splineTo(new Vector2d(50, 40), Math.toRadians(0))
                .splineToConstantHeading(new Vector2d(55, 10), Math.toRadians(0))
                .forward(25)
                .build());

        meepMeep.setBackground(MeepMeep.Background.FIELD_INTOTHEDEEP_JUICE_DARK)
                .setDarkMode(true)
                .setBackgroundAlpha(0.95f)
                .addEntity(myBot)
                .start();
    }
}