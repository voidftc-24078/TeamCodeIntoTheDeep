package org.firstinspires.ftc.teamcode

import com.acmerobotics.roadrunner.geometry.Pose2d
import com.acmerobotics.roadrunner.geometry.Vector2d
import com.arcrobotics.ftclib.command.CommandScheduler
import org.firstinspires.ftc.teamcode.drive.DriveConstants
import org.firstinspires.ftc.teamcode.states.Side
import org.firstinspires.ftc.teamcode.subsystems.Odometry
import org.firstinspires.ftc.teamcode.trajectorysequence.TrajectorySequence

class Trajectories(val side: Side?) {
    lateinit var initPose: Pose2d
    private val robot: Jeffery = Jeffery.getInstance()
    val commandScheduler: CommandScheduler = CommandScheduler.getInstance()
    val commands = Commands.instance 
    val forwardDir: Double = Math.toRadians(270.0)
    val trajSeqBuilder = robot.odometry.trajectorySequenceBuilder(robot.odometry.poseEstimate)
    val trajBuilder = robot.odometry.trajectoryBuilder(robot.odometry.poseEstimate)
    val getFirstSampleSpline: TrajectorySequence = trajSeqBuilder
            .splineTo(Poses.firstSamplePos, forwardDir)
            .build()
    val pushPreload: TrajectorySequence = trajSeqBuilder
            .setAccelConstraint(Odometry.getAccelerationConstraint(50.0))
            .strafeTo(Vector2d(56.0, initPose.y - 2))
            .resetAccelConstraint()
            .strafeRight(8.0)
            .build()
    fun getSample(sample: Int) = trajSeqBuilder
            .strafeTo(Vector2d(
                Poses.firstSamplePos.x+(9.8*(sample-1)),
                Poses.firstSamplePos.y
            )).build()
    val toHighBasket: TrajectorySequence = trajSeqBuilder // goto high basket
        .lineToSplineHeading(Poses.backFacingBasket)
        .build()
    fun getNextSample(sample: Int): TrajectorySequence = trajSeqBuilder // get another sample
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

    //        TrajectorySequence goToChamber = robot.odometry.trajectorySequenceBuilder(initPose)
    //                .setAccelConstraint(Odometry.getAccelerationConstraint(40.0))
    //                .splineTo(chamberPos,forwardDir)
    //                .build();
    var park: TrajectorySequence = trajSeqBuilder
            //                .setAccelConstraint(Odometry.getAccelerationConstraint(22.0))
            //                .setVelConstraint(Odometry.getVelocityConstraint(50.0, DriveConstants.MAX_ANG_VEL, DriveConstants.TRACK_WIDTH))
            .lineToSplineHeading(Poses.infrontOfParkPose) //                .resetConstraints()
            .lineToSplineHeading(Poses.ascentParkPos)
            .build()

    init {
        instance = this

        initPose = if (side == Side.LEFT) {
            Poses.leftStartPos
        } else if (side==null) {
            Poses.ascentParkPos
        } else {
            Poses.rightStartPos
        }
        robot.odometry.poseEstimate = initPose
    }

    companion object {
        lateinit var instance: Trajectories
            private set
    }
}
