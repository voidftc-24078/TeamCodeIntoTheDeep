package org.firstinspires.ftc.teamcode.cmds

import org.firstinspires.ftc.teamcode.Jeffery
import org.firstinspires.ftc.teamcode.builder.cmd
import org.firstinspires.ftc.teamcode.subsystems.Arm
import org.firstinspires.ftc.teamcode.states.PivotState
import org.firstinspires.ftc.teamcode.states.SlideState

val arm: Arm = Jeffery.getInstance().arm

fun pivotMove(pos: Double) = cmd {
    onInitialize {
        arm.movePivot(pos)
    }
    isFinished {
        arm.pivotIsFinished
    }
}

fun pivotSet(state: PivotState) = cmd {
    onInitialize {
        arm.setPivot(state)
    }
    isFinished {
        arm.pivotIsFinished
    }
}

fun slideSet(state: SlideState) = cmd {
    onInitialize {
        arm.setSlide(state)
    }
    isFinished {
        arm.slideIsFinished
    }
}

fun slideMove(pos: Double) = cmd {
    onInitialize {
        arm.moveSlide(pos)
    }
    isFinished {
        arm.slideIsFinished
    }
}
