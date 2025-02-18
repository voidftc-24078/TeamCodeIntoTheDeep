package org.firstinspires.ftc.teamcode

import com.acmerobotics.roadrunner.geometry.Pose2d
import com.acmerobotics.roadrunner.geometry.Vector2d
import org.firstinspires.ftc.teamcode.drive.DriveConstants
import org.firstinspires.ftc.teamcode.states.Side
import org.firstinspires.ftc.teamcode.subsystems.Odometry
import org.firstinspires.ftc.teamcode.trajectorysequence.TrajectorySequence
import org.firstinspires.ftc.teamcode.util.trajSeqBuilder
import org.firstinspires.ftc.teamcode.util.trajBuilder
import java.lang.Math.toRadians

class Trajectories(val robot: Jeffery, val side: Side?) {
    val initPose: Pose2d
    init {
        initPose = if (side == Side.LEFT) {
            Poses.leftStartPos
        } else if (side==null) {
            Poses.ascentParkPos
        } else {
            Poses.rightStartPos
        }
        robot.odometry.poseEstimate = initPose
        robot.lastPose=initPose
    }
    val forwardDir: Double = toRadians(270.0)

    val pushPreload: TrajectorySequence = robot.odometry.trajectorySequenceBuilder(robot.lastPose)
            .setAccelConstraint(Odometry.getAccelerationConstraint(50.0))
            .strafeTo(Vector2d(56.0, initPose.y - 2))
            .resetAccelConstraint()
            .strafeRight(8.0)
            .build()

    fun getSample(sample: Int, lastPose: Pose2d = robot.lastPose) = robot.odometry.trajectorySequenceBuilder(lastPose)
        .strafeTo(Vector2d(
            Poses.firstSamplePos.x+(9.8*(sample-1)),
            Poses.firstSamplePos.y
        )).build()

    val toBasket: TrajectorySequence = trajSeqBuilder() // goto high basket
        .lineToSplineHeading(Poses.backFacingBasket)
        .build()

    fun getNextSample(sample: Int): TrajectorySequence = trajSeqBuilder() // get another sample
            .lineToSplineHeading(
                Pose2d(
                    Poses.firstSamplePos.x+(9.8*sample-1),
                    Poses.backFacingBasket.y - 5,
                    forwardDir
                )
            )
            .setAccelConstraint(Odometry.getAccelerationConstraint(22.0))
            .setVelConstraint(
                Odometry.getVelocityConstraint(
                    20.0,
                    DriveConstants.MAX_ANG_VEL,
                    DriveConstants.TRACK_WIDTH
                )
            )
            .lineToConstantHeading(Vector2d(
                Poses.firstSamplePos.x+(9.8*sample-1),
                Poses.firstSamplePos.y
            ))
            .resetConstraints()
            .build()

    fun park(): TrajectorySequence = trajSeqBuilder()
        //.setAccelConstraint(Odometry.getAccelerationConstraint(22.0))
        //.setVelConstraint(Odometry.getVelocityConstraint(50.0, DriveConstants.MAX_ANG_VEL, DriveConstants.TRACK_WIDTH))
        .lineToSplineHeading(Poses.infrontOfParkPose)
        //.resetConstraints()
        .lineToSplineHeading(Poses.ascentParkPos)
        .build()

    fun driveToChamber(specimen: Int): TrajectorySequence = trajSeqBuilder()
        .lineToSplineHeading(Pose2d(
            Poses.chamberPos.x + (specimen*3.5),
            Poses.chamberPos.y,
            Poses.chamberPos.heading
        ))
        .build()

    fun driveToGetSpecimen(): TrajectorySequence = trajSeqBuilder()
        .splineToConstantHeading(Vector2d(Poses.getSpecimenPos.x,Poses.getSpecimenPos.y-12), toRadians(90.0))
        .splineToConstantHeading(Poses.getSpecimenPos.vec(), toRadians(90.0))
        .build()

    fun pushRightSpikes(): TrajectorySequence = trajSeqBuilder()
//        .forward(5.0)
        .setVelConstraint(
            Odometry.getVelocityConstraint(
                30.0,
                DriveConstants.MAX_ANG_VEL,
                DriveConstants.TRACK_WIDTH
            )
        )
        .splineToSplineHeading(Pose2d(-22.0,45.0, toRadians(90.0)),toRadians(180.0))
        .splineToConstantHeading(Vector2d(-35.0,34.0),toRadians(-90.0))
        .lineToConstantHeading(Vector2d(-35.0,22.0))
        .splineToConstantHeading(Vector2d(Poses.fSampleX,12.0),toRadians(90.0))
        .waitSeconds(0.0)
        .lineToConstantHeading(Vector2d(Poses.fSampleX,Poses.dPush))
        .lineToConstantHeading(Vector2d(Poses.fSampleX,12.0))
        .waitSeconds(0.0)
        .splineToConstantHeading(Vector2d(Poses.fSampleX-Poses.ss,12.0),toRadians(-270.0))
        .lineToConstantHeading(Vector2d(Poses.fSampleX-Poses.ss,Poses.dPush))
        .lineToConstantHeading(Vector2d(Poses.fSampleX-Poses.ss,12.0))
        .waitSeconds(0.0)
        .splineToConstantHeading(Vector2d(Poses.fSampleX-Poses.ss*2,12.0),toRadians(-270.0))
        .lineToConstantHeading(Vector2d(Poses.fSampleX-Poses.ss*2,Poses.dPush))
        .resetVelConstraint()
        .build()
}
