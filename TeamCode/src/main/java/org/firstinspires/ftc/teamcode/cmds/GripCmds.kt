package org.firstinspires.ftc.teamcode.cmds

import org.firstinspires.ftc.teamcode.Jeffery
import org.firstinspires.ftc.teamcode.builder.cmd
import org.firstinspires.ftc.teamcode.states.ClawState
import org.firstinspires.ftc.teamcode.states.PivotState
import org.firstinspires.ftc.teamcode.states.SlideState
import org.firstinspires.ftc.teamcode.states.WristState

val grip = Jeffery.getInstance().grip

fun clawSet(state: ClawState) = cmd {
    onInitialize {
        grip.setClaw(state)
    }
    isFinished {
       grip.hasClawFinished()
    }
}

fun openClaw() = clawSet(ClawState.OPEN)
fun closeClaw() = clawSet(ClawState.CLOSED)

fun wristSet(state: WristState) = cmd {
    onInitialize {
        grip.setWrist(state)
    }
    isFinished {
        grip.hasWristFinished()
    }
}

fun wristUp() = wristSet(WristState.UP)
fun wristDown() = wristSet(WristState.DOWN)
fun wristDrive() = wristSet(WristState.DRIVE)