package org.firstinspires.ftc.teamcode.opmodes

import com.arcrobotics.ftclib.command.SequentialCommandGroup
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import org.firstinspires.ftc.teamcode.AutoCmds
import org.firstinspires.ftc.teamcode.Commands
import org.firstinspires.ftc.teamcode.Trajectories
import org.firstinspires.ftc.teamcode.states.Alliance
import org.firstinspires.ftc.teamcode.states.ClawState
import org.firstinspires.ftc.teamcode.states.Side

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
                acmds.parkRight() 
            )
        ))
    }

    override fun periodic() {
        val poseEstimate = robot.odometry.poseEstimate
        telemetry.addData("x", poseEstimate.x)
        telemetry.addData("y", poseEstimate.y)
        telemetry.addData("heading", poseEstimate.heading)
    }
    override fun runDuringInit() {
        if (gamepad1.a) {
            robot.grip.setClaw(ClawState.CLOSED)
        }
        if (gamepad1.b) {
            robot.grip.setClaw(ClawState.OPEN)
        }
    }
}

