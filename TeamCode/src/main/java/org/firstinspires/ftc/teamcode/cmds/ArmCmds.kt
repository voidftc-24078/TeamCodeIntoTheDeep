package org.firstinspires.ftc.teamcode.cmds

import com.arcrobotics.ftclib.command.InstantCommand
import com.arcrobotics.ftclib.command.SequentialCommandGroup
import com.arcrobotics.ftclib.command.WaitUntilCommand
import org.firstinspires.ftc.teamcode.Jeffery
import org.firstinspires.ftc.teamcode.builder.cmd
import org.firstinspires.ftc.teamcode.subsystems.Arm
import org.firstinspires.ftc.teamcode.states.PivotState
import org.firstinspires.ftc.teamcode.states.SlideState

val arm: Arm = Jeffery.getInstance().arm

fun pivotMove(pos: Double) = SequentialCommandGroup(
    InstantCommand({arm.movePivot(pos)}),
    WaitUntilCommand { arm.pivotIsFinished() }
)

fun pivotSet(state: PivotState) = SequentialCommandGroup(
    InstantCommand({arm.setPivot(state)}),
    WaitUntilCommand { arm.pivotIsFinished() }
)

fun slideSet(state: SlideState) = SequentialCommandGroup(
    InstantCommand({arm.setSlide(state)}),
    WaitUntilCommand { arm.slideIsFinished() }
)

fun slideMove(pos: Double) = SequentialCommandGroup(
    InstantCommand({arm.moveSlide(pos)}),
    WaitUntilCommand { arm.slideIsFinished() }
)