package com.example.meepmeeptesting;

import static java.lang.Math.toRadians;

import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.acmerobotics.roadrunner.geometry.Vector2d;

import org.rowlandhall.meepmeep.MeepMeep;
import org.rowlandhall.meepmeep.roadrunner.DefaultBotBuilder;
import org.rowlandhall.meepmeep.roadrunner.entity.RoadRunnerBotEntity;

public class Left {
    public static void main(String[] args) {
        MeepMeep meepMeep = new MeepMeep(800);

        Pose2d initPose = new Pose2d(35.5, 62.0, toRadians(270.0));

        Pose2d backFacingBasket = new Pose2d(52, 54, toRadians(225));
        Vector2d firstSamplePos = new Vector2d(50, 37);
        Vector2d secondSamplePos = new Vector2d(
                firstSamplePos.getX()+9.5,
                firstSamplePos.getY()
        );
        Vector2d chamberPos = new Vector2d(0,35);
        Vector2d aboveFirstSamplePos = new Vector2d(firstSamplePos.getX(), 42);
        Pose2d infrontOfParkPose = new Pose2d(55,10,toRadians(0));
        double ss = 9.8;
        Pose2d ascentParkPos = new Pose2d(
                infrontOfParkPose.getX() - 32.0,
                infrontOfParkPose.getY(),
                infrontOfParkPose.getHeading()
        );
        RoadRunnerBotEntity myBot = new DefaultBotBuilder(meepMeep)
                // Set bot constraints: maxVel, maxAccel, maxAngVel, maxAngAccel, track width
                .setConstraints(98.7894836, 98.7894836, Math.toRadians(180), Math.toRadians(180), 12.22)
                .followTrajectorySequence(drive -> drive.trajectorySequenceBuilder(initPose)
                        .lineToSplineHeading(backFacingBasket)
                        .lineToSplineHeading(new Pose2d(
                                firstSamplePos.getX(),
                                firstSamplePos.getY() + 5,
                                toRadians(270)
                        ))
                        .lineToConstantHeading(firstSamplePos)
                        .lineToSplineHeading(backFacingBasket)
                        .lineToSplineHeading(new Pose2d(
                                firstSamplePos.getX()+ss,
                                firstSamplePos.getY() + 5,
                                toRadians(270)
                        ))
                        .lineToConstantHeading(new Vector2d(
                                firstSamplePos.getX()+ss,
                                firstSamplePos.getY()
                        ))
                        .lineToSplineHeading(backFacingBasket)
                        .lineToSplineHeading(infrontOfParkPose)
                        .lineToSplineHeading(ascentParkPos)
                        .build());


        meepMeep.setBackground(MeepMeep.Background.FIELD_INTOTHEDEEP_JUICE_DARK)
                .setDarkMode(true)
                .setBackgroundAlpha(0.95f)
                .addEntity(myBot)
                .start();
    }
}