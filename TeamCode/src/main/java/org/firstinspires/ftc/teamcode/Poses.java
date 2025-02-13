package org.firstinspires.ftc.teamcode;

import static java.lang.Math.toRadians;

import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.acmerobotics.roadrunner.geometry.Vector2d;

public class Poses {
    public static Pose2d backFacingBasket = new Pose2d(52, 52, toRadians(225));
    public static Vector2d firstSamplePos = new Vector2d(50, 35);
    public static Vector2d secondSamplePos = new Vector2d(
            firstSamplePos.getX()+9.5,
            firstSamplePos.getY()
    );
    public static Vector2d chamberPos = new Vector2d(0,32);
    public static Vector2d aboveFirstSamplePos = new Vector2d(firstSamplePos.getX(), 40);
    public static Pose2d infrontOfParkPose = new Pose2d(55,8,Math.toRadians(0));
}
