package org.firstinspires.ftc.teamcode

import com.acmerobotics.roadrunner.geometry.Pose2d
import com.acmerobotics.roadrunner.geometry.Vector2d
import org.firstinspires.ftc.teamcode.drive.DriveConstants
import org.firstinspires.ftc.teamcode.states.Side
import org.firstinspires.ftc.teamcode.subsystems.Odometry
import org.firstinspires.ftc.teamcode.trajectorysequence.TrajectorySequence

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
    }
    val forwardDir: Double = Math.toRadians(270.0)
    fun trajSeqBuilder() = robot.odometry.trajectorySequenceBuilder(robot.odometry.poseEstimate)
    fun trajBuilder() = robot.odometry.trajectoryBuilder(robot.odometry.poseEstimate)

    val pushPreload: TrajectorySequence = trajSeqBuilder()
            .setAccelConstraint(Odometry.getAccelerationConstraint(50.0))
            .strafeTo(Vector2d(56.0, initPose.y - 2))
            .resetAccelConstraint()
            .strafeRight(8.0)
            .build()

    fun getSample(sample: Int) = trajSeqBuilder()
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
        .splineToSplineHeading(Poses.getSpecimenPos, 0.0)
        .build()
}
