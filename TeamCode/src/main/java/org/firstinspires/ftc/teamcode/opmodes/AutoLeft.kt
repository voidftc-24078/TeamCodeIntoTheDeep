package org.firstinspires.ftc.teamcode.opmodes

import com.arcrobotics.ftclib.command.SequentialCommandGroup
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import org.firstinspires.ftc.teamcode.AutoCmds
import org.firstinspires.ftc.teamcode.Commands
import org.firstinspires.ftc.teamcode.Commands.FollowTrajectorySequence
import org.firstinspires.ftc.teamcode.Trajectories
import org.firstinspires.ftc.teamcode.states.Alliance
import org.firstinspires.ftc.teamcode.states.HighLow
import org.firstinspires.ftc.teamcode.states.Side
import org.firstinspires.ftc.teamcode.util.run

@Autonomous(name = "AutoLeft")
open class AutoLeft() : BaseOpMode() {
    lateinit var cmds: Commands
    lateinit var traj: Trajectories
    lateinit var acmds: AutoCmds

    init {
        alliance = Alliance.BLUE
        side = Side.LEFT
    }

    override fun initialize() {
//        robot.auto = true
        traj = Trajectories(robot, side)
        cmds = Commands(robot, driver, slideAdjustSpeed)
        acmds = AutoCmds(robot, traj, cmds, driver)
    }

    override fun start() {
        commandScheduler.schedule(cmds.initCommand().andThen(
            SequentialCommandGroup(
                cmds.prepPickup(),
                traj.pushPreload().run(),
                traj.getSample(1).run(),
                acmds.deliverSampleToBasket(HighLow.HIGH),
                cmds.comeBack(),
                traj.getNextSample(2).run(),
                acmds.deliverSampleToBasket(HighLow.HIGH),
                cmds.comeBack(),
                acmds.park()
            )
        ))
    }

    override fun periodic() {
        val poseEstimate = robot.odometry.poseEstimate
        telemetry.addData("x", poseEstimate.x)
        telemetry.addData("y", poseEstimate.y)
        telemetry.addData("h", poseEstimate.heading)
        telemetry.addData("lastPose x", robot.lastPose.x)
        telemetry.addData("lastPose y", robot.lastPose.y)
        telemetry.addData("lastPose h", robot.lastPose.heading)
    }
}

