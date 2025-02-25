package org.firstinspires.ftc.teamcode

import com.acmerobotics.dashboard.config.Config
import com.acmerobotics.roadrunner.geometry.Pose2d
import com.acmerobotics.roadrunner.geometry.Vector2d
import java.lang.Math.toRadians

@Config
object Poses {
    @JvmField var getSpY = 56.0
    @JvmField var backFacingBasket: Pose2d = Pose2d(52.0, 52.0, toRadians(225.0))
    @JvmField var firstSamplePos: Vector2d = Vector2d(50.0, 35.0)
    @JvmField var secondSamplePos: Vector2d = Vector2d(
        firstSamplePos.x + 9.5,
        firstSamplePos.y
    )
    @JvmField var aboveFirstSamplePos: Vector2d = Vector2d(
        firstSamplePos.x, 40.0
    )
    @JvmField var infrontOfParkPose: Pose2d = Pose2d(55.0, 8.0, toRadians(0.0))
    @JvmField var ascentParkPos: Pose2d = Pose2d(
        infrontOfParkPose.x - 32.0,
        infrontOfParkPose.y,
        infrontOfParkPose.heading
    )
    @JvmField var leftStartPos: Pose2d = Pose2d(35.5, 60.0, toRadians(270.0))
    @JvmField var rightStartPos: Pose2d = Pose2d(-12.0, 60.0, toRadians(270.0))

    @JvmField var chamberPos: Pose2d = Pose2d(0.0, 33.0, toRadians(90.0))
    @JvmField var getSpecimenPos: Pose2d = Pose2d(-38.0, getSpY, toRadians(90.0))

    @JvmField var dPush: Double = 55.0
    @JvmField var fSampleX: Double = -42.0
    @JvmField var ss: Double = 9.8
    @JvmField var specimenSpacing: Double = 3.5
}
