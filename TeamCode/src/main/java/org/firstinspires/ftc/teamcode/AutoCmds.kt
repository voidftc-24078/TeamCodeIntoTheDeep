package org.firstinspires.ftc.teamcode

import com.arcrobotics.ftclib.command.Command
import com.arcrobotics.ftclib.command.ConditionalCommand
import com.arcrobotics.ftclib.command.InstantCommand
import com.arcrobotics.ftclib.command.ParallelCommandGroup
import com.arcrobotics.ftclib.command.SequentialCommandGroup
import com.arcrobotics.ftclib.command.WaitCommand
import com.arcrobotics.ftclib.gamepad.GamepadEx
import org.firstinspires.ftc.teamcode.Commands.FollowTrajectorySequence
import org.firstinspires.ftc.teamcode.builder.cmd
import org.firstinspires.ftc.teamcode.states.HighLow
import org.firstinspires.ftc.teamcode.states.PivotState
import org.firstinspires.ftc.teamcode.states.SlideState
import org.firstinspires.ftc.teamcode.tuning.ArmTuning
import org.firstinspires.ftc.teamcode.tuning.GripTuning
import org.firstinspires.ftc.teamcode.util.run

class AutoCmds(
    val robot: Jeffery,
    val traj: Trajectories,
    val cmds: Commands,
    val driver: GamepadEx,
) {
    fun basket(basket: HighLow) = ParallelCommandGroup(
        cmds.goBasket(basket),
        traj.toBasket().run()
    )

    fun park(): Command = ParallelCommandGroup(
        traj.park().run(),
        cmds.slideSet(SlideState.IN),
        cmds.pivotMove(ArmTuning.pivotUpPosition - 2.0)
    )

    fun chamber(specimen: Int) = SequentialCommandGroup(
            cmds.depositSpecimen().alongWith(
                traj.driveToChamber(specimen).run()
            ),
            cmds.hookSpecimen(),
            cmds.exitChamber(),
    )

    fun cycleChamber(specimen: Int) = SequentialCommandGroup(
        cmds.depositSpecimen().alongWith(
            traj.cycleSpecimen(specimen).run()
        ),
        cmds.hookSpecimen(),
        cmds.openClaw(),
        cmds.getSpecimenAuto()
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

    fun getNextSample(sample: Int) = cmds.comeBack().alongWith(traj.getNextSample(sample).run())

    fun getSpecimen() = SequentialCommandGroup(
        cmds.getSpecimenAuto().alongWith(traj.driveToGetSpecimen().run()),
        cmds.closeClaw()
    )

    fun pushRightSpikeMarks() = ParallelCommandGroup(
        cmds.wristDown(), cmds.closeClaw(), cmds.pivotMove(57.0),
        traj.pushRightSpikes().run()
    )


    fun parkRight() = cmds.closeClaw().alongWith(traj.parkRight().run()).alongWith(cmds.pivotSet(PivotState.MIDDLE))
}