package org.firstinspires.ftc.teamcode.util

import com.acmerobotics.roadrunner.geometry.Pose2d
import com.acmerobotics.roadrunner.trajectory.Trajectory
import com.acmerobotics.roadrunner.trajectory.TrajectoryBuilder
import com.arcrobotics.ftclib.command.Command
import com.arcrobotics.ftclib.command.CommandBase
import org.firstinspires.ftc.teamcode.Commands
import org.firstinspires.ftc.teamcode.Jeffery
import org.firstinspires.ftc.teamcode.builder.cmd
import org.firstinspires.ftc.teamcode.trajectorysequence.TrajectorySequence
import org.firstinspires.ftc.teamcode.trajectorysequence.TrajectorySequenceBuilder

val startPose: Pose2d
    get() = Jeffery.instance.odometry.poseEstimate

//fun TrajectorySequence.asLambda(): (Pose2d) -> TrajectorySequence = { this }
//fun Trajectory.asLambda(): (Pose2d) -> Trajectory = { this }

fun ((Pose2d) -> TrajectorySequence).run() = Commands.Run(this)
fun ((Pose2d) -> Trajectory).run() = Commands.RunTraj(this) 

fun trajSeqBuilder(start: Pose2d): TrajectorySequenceBuilder {
    return Jeffery.instance.odometry.trajectorySequenceBuilder(start)
//    return Jeffery.instance.odometry.trajectorySequenceBuilder(startPose)
}
fun trajBuilder(start: Pose2d): TrajectoryBuilder {
    return Jeffery.instance.odometry.trajectoryBuilder(start)
//    return  Jeffery.instance.odometry.trajectoryBuilder(startPose)
}

fun tSBuilder(chain: TrajectorySequenceBuilder.() -> TrajectorySequence): (Pose2d) -> TrajectorySequence {
    return { start: Pose2d ->
        trajSeqBuilder(start).chain()
    }
}

fun tBuilder(chain: TrajectoryBuilder.() -> Trajectory): (Pose2d) -> Trajectory {
    return { x: Pose2d ->
        trajBuilder(x).chain()
    }
}

fun turn(angle: Double): Command {
    return { x: Pose2d -> trajSeqBuilder(x).turn(angle).build()}.run()
}

fun noop() = cmd{}

fun Double.toRadians(): Double = Math.toRadians(this)
