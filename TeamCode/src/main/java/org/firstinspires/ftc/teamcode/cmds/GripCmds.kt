package org.firstinspires.ftc.teamcode.cmds

import com.arcrobotics.ftclib.command.InstantCommand
import com.arcrobotics.ftclib.command.SequentialCommandGroup
import com.arcrobotics.ftclib.command.WaitUntilCommand
import org.firstinspires.ftc.teamcode.Jeffery
import org.firstinspires.ftc.teamcode.subsystems.Grip
import org.firstinspires.ftc.teamcode.builder.cmd
import org.firstinspires.ftc.teamcode.states.ClawState
import org.firstinspires.ftc.teamcode.states.WristState

val grip: Grip = Jeffery.getInstance().grip

fun clawSet(state: ClawState) = SequentialCommandGroup(
    InstantCommand({grip.setClaw(state)}),
    WaitUntilCommand { grip.hasClawFinished() }
)

fun openClaw() = clawSet(ClawState.OPEN)
fun closeClaw() = clawSet(ClawState.CLOSED)

fun wristSet(state: WristState) = SequentialCommandGroup(
    InstantCommand({grip.setWrist(state)}),
    WaitUntilCommand { grip.hasWristFinished() }
)

fun wristUp() = wristSet(WristState.UP)
fun wristDown() = wristSet(WristState.DOWN)
fun wristDrive() = wristSet(WristState.DRIVE)