package org.firstinspires.ftc.teamcode.opmodes

import com.arcrobotics.ftclib.command.SequentialCommandGroup
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import org.firstinspires.ftc.teamcode.AutoCmds
import org.firstinspires.ftc.teamcode.Commands
import org.firstinspires.ftc.teamcode.Trajectories
import org.firstinspires.ftc.teamcode.states.Alliance
import org.firstinspires.ftc.teamcode.states.ClawState
import org.firstinspires.ftc.teamcode.states.HighLow
import org.firstinspires.ftc.teamcode.states.Side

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
        robot.auto = true
        traj = Trajectories(robot, side)
        cmds = Commands(robot, driver, config.slideAdjustSpeed)
        acmds = AutoCmds(robot, traj, cmds, driver)
    }

    override fun start() {
        commandScheduler.schedule(cmds.initCommand().alongWith(
            SequentialCommandGroup(
//                cmds.prepPickup(),
//                traj.pushPreload().run(),
                acmds.deliverSampleToBasket(HighLow.HIGH),
                acmds.getNextSample(1),
                acmds.deliverSampleToBasket(HighLow.HIGH),
                acmds.getNextSample(2),
                acmds.deliverSampleToBasket(HighLow.HIGH),
                acmds.park()
            )
        ))
    }

    override fun periodic() {
        val poseEstimate = robot.odometry.poseEstimate
        telemetry.addData("x", poseEstimate.x)
        telemetry.addData("y", poseEstimate.y)
        telemetry.addData("h", poseEstimate.heading)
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

