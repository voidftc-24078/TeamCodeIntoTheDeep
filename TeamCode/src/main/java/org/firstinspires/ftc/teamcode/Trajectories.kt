package org.firstinspires.ftc.teamcode

import com.acmerobotics.roadrunner.geometry.Pose2d
import com.acmerobotics.roadrunner.geometry.Vector2d
import com.arcrobotics.ftclib.command.CommandScheduler
import com.arcrobotics.ftclib.command.ParallelCommandGroup
import org.firstinspires.ftc.teamcode.Commands.FollowTrajectorySequence
import org.firstinspires.ftc.teamcode.drive.DriveConstants
import org.firstinspires.ftc.teamcode.states.Side
import org.firstinspires.ftc.teamcode.subsystems.Odometry
import org.firstinspires.ftc.teamcode.trajectorysequence.TrajectorySequence

class Trajectories(val side: Side) {
    lateinit var initPose: Pose2d
    private val robot: Jeffery = Jeffery.getInstance()
    val commandScheduler: CommandScheduler = CommandScheduler.getInstance()
    val commands = Commands.instance
    val forwardDir: Double = Math.toRadians(270.0)
    val getFirstSampleSpline: TrajectorySequence =
        robot.odometry.trajectorySequenceBuilder(initPose)
            .splineTo(Poses.firstSamplePos, forwardDir)
            .build()
    val getFirstSample: TrajectorySequence =
        robot.odometry.trajectorySequenceBuilder(initPose) // get first sample
            .setAccelConstraint(Odometry.getAccelerationConstraint(50.0))
            .strafeTo(Vector2d(56.0, initPose.y - 2))
            .resetAccelConstraint()
            .strafeRight(8.0)
            .strafeTo(Poses.firstSamplePos)
            .build()
    val toHighBasket: TrajectorySequence = robot.odometry.trajectorySequenceBuilder(
        Pose2d(
            Poses.firstSamplePos,
            forwardDir
        )
    ) // goto high basket
        .lineToSplineHeading(Poses.backFacingBasket)
        .build()
    var getNextSample: TrajectorySequence =
        robot.odometry.trajectorySequenceBuilder(Poses.backFacingBasket) // get another sample
            .lineToSplineHeading(
                Pose2d(
                    Poses.secondSamplePos.x,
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
            .lineToConstantHeading(Poses.secondSamplePos)
            .resetConstraints()
            .build()

    //        TrajectorySequence goToChamber = robot.odometry.trajectorySequenceBuilder(initPose)
    //                .setAccelConstraint(Odometry.getAccelerationConstraint(40.0))
    //                .splineTo(chamberPos,forwardDir)
    //                .build();
    var park: TrajectorySequence =
        robot.odometry.trajectorySequenceBuilder(Poses.backFacingBasket) // park
            //                .setAccelConstraint(Odometry.getAccelerationConstraint(22.0))
            //                .setVelConstraint(Odometry.getVelocityConstraint(50.0, DriveConstants.MAX_ANG_VEL, DriveConstants.TRACK_WIDTH))
            .lineToSplineHeading(Poses.infrontOfParkPose) //                .resetConstraints()
            .back(32.0)
            .build()

    var highBasket: ParallelCommandGroup = ParallelCommandGroup(
        commands.goHighBasket(),
        FollowTrajectorySequence(toHighBasket)
    )

    init {
        initPose = if (side == Side.LEFT) {
            Pose2d(35.5, 60.0, Math.toRadians(270.0))
        } else {
            Pose2d(
                -12.0,
                60.0,
                Math.toRadians(270.0)
            )
        }
        robot.odometry.poseEstimate = initPose
    }
}
