package org.firstinspires.ftc.teamcode.opmodes

import com.arcrobotics.ftclib.command.SequentialCommandGroup
import org.firstinspires.ftc.teamcode.Commands
import org.firstinspires.ftc.teamcode.Commands.FollowTrajectorySequence
import org.firstinspires.ftc.teamcode.Trajectories
import org.firstinspires.ftc.teamcode.builder.cmd
import org.firstinspires.ftc.teamcode.states.Alliance
import org.firstinspires.ftc.teamcode.states.Side

open class Auto(
    theAlliance: Alliance,
    theSide: Side
) : BaseOpMode() {
    lateinit var cmds: Commands
    lateinit var traj: Trajectories

    init {
        alliance = theAlliance
        side = theSide
    }

    override fun initialize() {
        autonomous = true
        traj = Trajectories(robot, side)
        cmds = Commands(robot, traj, driver, slideAdjustSpeed)
    }

    override fun start() {
        commandScheduler.schedule(cmds.initCommand().andThen(
            SequentialCommandGroup(
                cmds.prepPickup().alongWith(
                    FollowTrajectorySequence(traj.pushPreload)
                ),
                cmds.cycleSample(1),
                cmds.comeBack().alongWith(
                    FollowTrajectorySequence(traj.getNextSample(2))
                ),
                cmds.cycleSample(2),
                cmds.comeBack(),
                cmds.park()
            )
        ))
    }

    override fun periodic() {
        val poseEstimate = robot.odometry.poseEstimate
        telemetry.addData("x", poseEstimate.x)
        telemetry.addData("y", poseEstimate.y)
        telemetry.addData("heading", poseEstimate.heading)
    }
}

