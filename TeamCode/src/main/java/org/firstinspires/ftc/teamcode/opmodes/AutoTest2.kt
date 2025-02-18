package org.firstinspires.ftc.teamcode.opmodes

import com.acmerobotics.roadrunner.geometry.Pose2d
import com.acmerobotics.roadrunner.geometry.Vector2d
import com.acmerobotics.roadrunner.trajectory.Trajectory
import com.arcrobotics.ftclib.command.SequentialCommandGroup
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import org.firstinspires.ftc.teamcode.Commands
import org.firstinspires.ftc.teamcode.Commands.FollowTrajectory
import org.firstinspires.ftc.teamcode.Trajectories
import org.firstinspires.ftc.teamcode.states.Alliance
import org.firstinspires.ftc.teamcode.states.Side
import org.firstinspires.ftc.teamcode.trajectorysequence.TrajectorySequence
import org.firstinspires.ftc.teamcode.util.run
import org.firstinspires.ftc.teamcode.util.trajBuilder
import org.firstinspires.ftc.teamcode.util.trajSeqBuilder

@Autonomous(name = "circle field")
class AutoTest2 : BaseOpMode() {
    lateinit var cmds: Commands
    lateinit var traj: Trajectories

    override fun initialize() {
//        robot.auto = true
        traj = Trajectories(robot, side)
        cmds = Commands(robot, driver, slideAdjustSpeed)
        alliance = Alliance.BLUE
        side = Side.LEFT
    }

    override fun start() {
        val circleField: (Pose2d) -> TrajectorySequence = { x ->
            trajSeqBuilder(x)
                .lineToConstantHeading(Vector2d(traj.initPose.x, -32.0))
                .splineTo(Vector2d(-16.0, -50.0), Math.toRadians(180.0))
                .splineTo(Vector2d(-36.0, -40.0), Math.toRadians(90.0))
                .forward(65.0)
                .splineToConstantHeading(Vector2d(0.0, 56.0), Math.toRadians(0.0))
                .build()
        }

        commandScheduler.schedule(cmds.initCommand().andThen(
            SequentialCommandGroup(
                circleField.run(),
                cmds.intakeCommand(),
                { x: Pose2d -> trajBuilder(x)
                        .back(25.0)
                        .build()
                }.run()
            )
        ))
    }
}
