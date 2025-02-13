package org.firstinspires.ftc.teamcode.opmodes

import com.arcrobotics.ftclib.command.InstantCommand
import com.arcrobotics.ftclib.command.ParallelCommandGroup
import com.arcrobotics.ftclib.command.SequentialCommandGroup
import com.arcrobotics.ftclib.command.WaitCommand
import com.arcrobotics.ftclib.command.WaitUntilCommand
import org.firstinspires.ftc.teamcode.Commands
import org.firstinspires.ftc.teamcode.Commands.FollowTrajectorySequence
import org.firstinspires.ftc.teamcode.Trajectories
import org.firstinspires.ftc.teamcode.states.Alliance
import org.firstinspires.ftc.teamcode.states.ClawState
import org.firstinspires.ftc.teamcode.states.PivotState
import org.firstinspires.ftc.teamcode.states.Side
import org.firstinspires.ftc.teamcode.states.SlideState
import org.firstinspires.ftc.teamcode.states.WristState
import org.firstinspires.ftc.teamcode.subsystems.Arm

open class Auto(
    theAlliance: Alliance,
    theSide: Side
) : BaseOpMode() {
    lateinit var commands: Commands
    lateinit var traj: Trajectories

    init {
        alliance = theAlliance
        side = theSide
    }

    override fun initialize() {
        autonomous = true
        commands = Commands(driver, slideAdjustSpeed)
        commands.init()
        traj = Trajectories(side)
    }

    override fun start() {
        commandScheduler.schedule(commands.initCommand())
        val seq = SequentialCommandGroup(
            commands.prepPickup().alongWith(
                FollowTrajectorySequence(traj.getFirstSample)
            ),
            commands.closeClaw(),
            traj.highBasket,
            commands.openClaw(),
            InstantCommand({ robot.grip.setWrist(WristState.DOWN) }),
            WaitUntilCommand { robot.grip.hasWristFinished() },
            InstantCommand({
                robot.grip.setClaw(ClawState.CLOSED)
                robot.arm.setPivot(PivotState.MIDDLE)
                robot.arm.moveSlide(2.5)
            }),
            WaitCommand(500),
            ParallelCommandGroup(
                SequentialCommandGroup(
                    WaitUntilCommand { robot.arm.slideIsFinished },
                    InstantCommand({ robot.arm.setPivot(PivotState.DOWN) }),
                    WaitUntilCommand { robot.arm.pivotPosition <= Arm.pivotHorizontalPosition + 5.0 },
                    InstantCommand({ robot.grip.setClaw(ClawState.OPEN) }),
                    WaitUntilCommand { robot.arm.pivotIsFinished }
                ),
                FollowTrajectorySequence(traj.getNextSample)
            ),
            commands.closeClaw(),
            traj.highBasket,  //                commands.openClaw,
            commands.openClaw(),
            InstantCommand({ robot.grip.setWrist(WristState.DOWN) }),
            WaitUntilCommand { robot.grip.hasWristFinished() },
            InstantCommand({
                robot.grip.setClaw(ClawState.CLOSED)
                robot.arm.setPivot(PivotState.MIDDLE)
                robot.arm.setSlide(SlideState.IN)
            }),
            WaitUntilCommand { robot.arm.slideIsFinished },
            FollowTrajectorySequence(traj.park),
            InstantCommand({ robot.arm.movePivot(Arm.pivotUpPosition - 2.0) })
        )
        commandScheduler.schedule(seq)
    }

    override fun periodic() {
        val poseEstimate = robot.odometry.poseEstimate
        telemetry.addData("x", poseEstimate.x)
        telemetry.addData("y", poseEstimate.y)
        telemetry.addData("heading", poseEstimate.heading)
    }
}

