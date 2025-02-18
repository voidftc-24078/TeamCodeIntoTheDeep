package org.firstinspires.ftc.teamcode.opmodes

import com.acmerobotics.roadrunner.geometry.Pose2d
import com.acmerobotics.roadrunner.geometry.Vector2d
import com.acmerobotics.roadrunner.trajectory.Trajectory
import com.qualcomm.robotcore.eventloop.opmode.Autonomous

@Autonomous(name = "AutoTest")
class AutoTest : BaseOpMode() {
    var traj: Trajectory? = null
    override fun initialize() {
//        robot.auto = true
        traj = robot.odometry.trajectoryBuilder(Pose2d())
            .splineTo(Vector2d(x, y), 0.0)
            .build()
    }

    override fun start() {
        robot.odometry.followTrajectory(traj)
    }

    companion object {
        var x: Double = 10.0
        var y: Double = 10.0
    }
}
