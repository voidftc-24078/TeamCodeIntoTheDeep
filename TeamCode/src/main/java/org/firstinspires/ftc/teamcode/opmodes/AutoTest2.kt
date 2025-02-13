package org.firstinspires.ftc.teamcode.opmodes

import com.acmerobotics.roadrunner.geometry.Vector2d
import com.acmerobotics.roadrunner.trajectory.Trajectory
import com.arcrobotics.ftclib.command.SequentialCommandGroup
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import org.firstinspires.ftc.teamcode.Commands
import org.firstinspires.ftc.teamcode.Commands.FollowTrajectory
import org.firstinspires.ftc.teamcode.Trajectories
import org.firstinspires.ftc.teamcode.states.Alliance
import org.firstinspires.ftc.teamcode.states.Side

@Autonomous(name = "circle field")
class AutoTest2 : BaseOpMode() {
    lateinit var cmds: Commands
    lateinit var traj: Trajectories

    override fun initialize() {
        autonomous = true
        traj = Trajectories(side)
        cmds = Commands(driver, slideAdjustSpeed)
        alliance = Alliance.BLUE
        side = Side.LEFT
    }

    override fun start() {
        cmds = Commands(driver, slideAdjustSpeed)

        val circleField: Trajectory = traj.trajBuilder
            .lineToConstantHeading(Vector2d(traj.initPose.x, -32.0))
            .splineTo(Vector2d(-16.0, -50.0), Math.toRadians(180.0))
            .splineTo(Vector2d(-36.0, -40.0), Math.toRadians(90.0))
            .forward(65.0)
            .splineToConstantHeading(Vector2d(0.0, 56.0), Math.toRadians(0.0))
            .build()

        commandScheduler.schedule(cmds.initCommand().andThen(
            SequentialCommandGroup(
                FollowTrajectory(circleField),
                cmds.intakeCommand().andThen(
                    FollowTrajectory(traj.trajBuilder
                        .back(25.0)
                        .build()
                    )
                )
            )
        ))
    }
}
