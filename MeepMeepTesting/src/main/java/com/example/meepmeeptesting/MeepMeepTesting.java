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

        Pose2d initPose=new Pose2d(0,32,toRadians(90));

        Pose2d backFacingBasket = new Pose2d(52, 52, toRadians(225));
        Vector2d firstSamplePos = new Vector2d(50, 34.5);
        Vector2d secondSamplePos = new Vector2d(
                firstSamplePos.getX()+9.5,
                firstSamplePos.getY()
        );
        Vector2d chamberPos = new Vector2d(0,32);
        Vector2d aboveFirstSamplePos = new Vector2d(firstSamplePos.getX(), 40);
        Pose2d infrontOfParkPose = new Pose2d(55,8,toRadians(0));
        double forwardDir = toRadians(270);
        Pose2d getSpecimenPos = new Pose2d(-36.0, 60.0, toRadians(90.0));
        RoadRunnerBotEntity myBot = new DefaultBotBuilder(meepMeep)
                // Set bot constraints: maxVel, maxAccel, maxAngVel, maxAngAccel, track width
                .setConstraints(98.7894836, 98.7894836, Math.toRadians(180), Math.toRadians(180), 12.22)
                .followTrajectorySequence(drive -> drive.trajectorySequenceBuilder(initPose)
//                        .strafeTo(new Vector2d(56, initPose.getY()-2))
//                        .splineToSplineHeading(getSpecimenPos, toRadians(180.0))
//                        .lineToSplineHeading(backFacingBasket)
//                        .lineToSplineHeading(new Pose2d(
//                                secondSamplePos.getX(),
//                                backFacingBasket.getY()-5,
//                                forwardDir
//                        ))
//                        .lineToConstantHeading(secondSamplePos)
//                        .lineToSplineHeading(backFacingBasket)
//                        .lineToSplineHeading(infrontOfParkPose)
//                        .back(32)
                        .build());


        meepMeep.setBackground(MeepMeep.Background.FIELD_INTOTHEDEEP_JUICE_DARK)
                .setDarkMode(true)
                .setBackgroundAlpha(0.95f)
                .addEntity(myBot)
                .start();
    }
}