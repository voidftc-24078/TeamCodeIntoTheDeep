package org.firstinspires.ftc.teamcode

import com.arcrobotics.ftclib.command.InstantCommand
import com.arcrobotics.ftclib.command.ParallelCommandGroup
import com.arcrobotics.ftclib.command.SequentialCommandGroup
import com.arcrobotics.ftclib.command.WaitCommand
import com.arcrobotics.ftclib.gamepad.GamepadEx
import org.firstinspires.ftc.teamcode.Commands.FollowTrajectorySequence
import org.firstinspires.ftc.teamcode.states.HighLow
import org.firstinspires.ftc.teamcode.states.PivotState
import org.firstinspires.ftc.teamcode.states.SlideState
import org.firstinspires.ftc.teamcode.tuning.ArmTuning

class AutoCmds(
    val robot: Jeffery,
    val traj: Trajectories,
    val cmds: Commands,
    val driver: GamepadEx,
) {
    fun basket(basket: HighLow) = ParallelCommandGroup(
        cmds.goBasket(basket),
        FollowTrajectorySequence(traj.toBasket)
    )

    fun park() = SequentialCommandGroup(
        FollowTrajectorySequence(traj.park()),
        InstantCommand({ robot.arm.movePivot(ArmTuning.pivotUpPosition - 2.0) })
    )

    fun chamber(specimen: Int) = SequentialCommandGroup(
        cmds.depositSpecimen().alongWith(
            FollowTrajectorySequence(traj.driveToChamber(specimen))
        ),
        cmds.hookSpecimen(),
        cmds.openClaw(),
        cmds.getSpecimen()
    )

    fun deliverSampleToBasket(basket: HighLow) = SequentialCommandGroup(
        cmds.closeClaw(),
        basket(basket),
        cmds.openClaw(),
        cmds.wristDown(),
        ParallelCommandGroup(
            cmds.closeClaw(),
            cmds.pivotSet(PivotState.MIDDLE),
            cmds.slideSet(SlideState.SLIGHTLYOUT)
        ),
        WaitCommand(500)
    )

    fun getSpecimen() = SequentialCommandGroup(
        FollowTrajectorySequence(traj.driveToGetSpecimen()),
        WaitCommand(500)
    )
}