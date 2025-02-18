package org.firstinspires.ftc.teamcode.util

import com.acmerobotics.roadrunner.geometry.Pose2d
import com.acmerobotics.roadrunner.trajectory.Trajectory
import com.arcrobotics.ftclib.command.Command
import org.firstinspires.ftc.teamcode.Commands
import org.firstinspires.ftc.teamcode.Jeffery
import org.firstinspires.ftc.teamcode.trajectorysequence.TrajectorySequence

fun TrajectorySequence.run(): Command = Commands.FollowTrajectorySequence(this)
fun Trajectory.run(): Command = Commands.FollowTrajectory(this)

fun trajSeqBuilder() = Jeffery.instance.odometry.trajectorySequenceBuilder(Jeffery.instance.lastPose)
fun trajBuilder() = Jeffery.instance.odometry.trajectoryBuilder(Jeffery.instance.lastPose)

fun turn(angle: Double): Command = trajSeqBuilder().turn(angle).build().run()

fun Double.toRadians(): Double = Math.toRadians(this)
