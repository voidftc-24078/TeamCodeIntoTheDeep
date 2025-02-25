package com.example.meepmeeptesting;

import static java.lang.Math.toRadians;

import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.acmerobotics.roadrunner.geometry.Vector2d;

import org.rowlandhall.meepmeep.MeepMeep;
import org.rowlandhall.meepmeep.roadrunner.DefaultBotBuilder;
import org.rowlandhall.meepmeep.roadrunner.entity.RoadRunnerBotEntity;

public class MeepMeepTesting2 {
    public static void main(String[] args) {
        MeepMeep meepMeep = new MeepMeep(800);

        Pose2d leftStartPos = new Pose2d(35.5, 60.0, toRadians(270.0));
        Pose2d rightStartPos = new Pose2d(-12.0, 60.0, toRadians(270.0));

        Pose2d startPose = rightStartPos;

        Pose2d chamberPose = new Pose2d(0.0, 32.0, toRadians(90));

        Pose2d getSpecimenPos = new Pose2d(-36.2, 60.0, toRadians(90.0));

        double dPush = 55;
        double fSampleX = -42;
        double ss = 9.8;

        RoadRunnerBotEntity myBot = new DefaultBotBuilder(meepMeep)
                // Set bot constraints: maxVel, maxAccel, maxAngVel, maxAngAccel, track width
                .setConstraints(60, 60, Math.toRadians(180), Math.toRadians(180), 12.22)
                .followTrajectorySequence(drive -> drive.trajectorySequenceBuilder(startPose)
                        .lineToSplineHeading(chamberPose)
                        .waitSeconds(0.2)
//                        .forward(5)
                        .splineToConstantHeading(new Vector2d(-22.0,45.0),toRadians(180.0))
                        .splineToConstantHeading(new Vector2d(-35.0,34.0),toRadians(-90.0))
                        .lineToConstantHeading(new Vector2d(-35,22))
                        .splineToConstantHeading(new Vector2d(fSampleX,12),toRadians(90))
                        .waitSeconds(0.0)
                        .lineToConstantHeading(new Vector2d(fSampleX,dPush+5))
                        .lineToConstantHeading(new Vector2d(fSampleX,12))
                        .waitSeconds(0)
                        .lineToConstantHeading(new Vector2d(fSampleX-ss,12))
                        .lineToConstantHeading(new Vector2d(fSampleX-ss,dPush))
                        .lineToConstantHeading(new Vector2d(fSampleX-ss,12))
                        .splineToConstantHeading(new Vector2d(fSampleX-ss*2,12),toRadians(-270))
                        .lineToConstantHeading(new Vector2d(fSampleX-ss*2,dPush))
                        .waitSeconds(0)
                        .lineToConstantHeading(new Vector2d(getSpecimenPos.getX(),getSpecimenPos.getY()-12))
                        .waitSeconds(0)
                        .lineToConstantHeading(getSpecimenPos.vec())
                        .lineToConstantHeading(new Vector2d(
                            getSpecimenPos.getX()+20,
                            getSpecimenPos.getY()-5
                        ))
                        .splineToConstantHeading(chamberPose.vec(), toRadians(270))
                        .lineToSplineHeading(new Pose2d(getSpecimenPos.getX(), rightStartPos.getY(), toRadians(270.0)))
                        .build());


        meepMeep.setBackground(MeepMeep.Background.FIELD_INTOTHEDEEP_JUICE_DARK)
                .setDarkMode(true)
                .setBackgroundAlpha(0.95f)
                .addEntity(myBot)
                .start();
    }
}