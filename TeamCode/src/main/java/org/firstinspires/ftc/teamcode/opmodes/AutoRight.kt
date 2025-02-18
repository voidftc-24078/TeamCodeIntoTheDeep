package org.firstinspires.ftc.teamcode.opmodes

import com.arcrobotics.ftclib.command.InstantCommand
import com.arcrobotics.ftclib.command.SequentialCommandGroup
import com.arcrobotics.ftclib.command.WaitCommand
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import org.firstinspires.ftc.teamcode.AutoCmds
import org.firstinspires.ftc.teamcode.Commands
import org.firstinspires.ftc.teamcode.Trajectories
import org.firstinspires.ftc.teamcode.states.Alliance
import org.firstinspires.ftc.teamcode.states.Side
import org.firstinspires.ftc.teamcode.util.run
import org.firstinspires.ftc.teamcode.util.toRadians
import org.firstinspires.ftc.teamcode.util.turn
import java.lang.Math.toRadians

@Autonomous(name = "AutoRight")
open class AutoRight() : BaseOpMode() {
    lateinit var cmds: Commands
    lateinit var traj: Trajectories
    lateinit var acmds: AutoCmds

    init {
        alliance = Alliance.BLUE
        side = Side.RIGHT
    }

    override fun initialize() {
        robot.auto = true
        traj = Trajectories(robot, side)
        cmds = Commands(robot, driver, config.slideAdjustSpeed)
        acmds = AutoCmds(robot, traj, cmds, driver)
    }

    override fun start() {
        commandScheduler.schedule(cmds.initRightCommand().alongWith(
            SequentialCommandGroup(
                acmds.chamber(0),
                acmds.pushRightSpikeMarks(),
//                turn(180.0.toRadians()),
                acmds.getSpecimen(),
                acmds.cycleChamber(-1),
                traj.parkRight().run()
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

