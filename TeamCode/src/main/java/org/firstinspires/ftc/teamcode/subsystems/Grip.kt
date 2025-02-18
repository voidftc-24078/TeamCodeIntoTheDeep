package org.firstinspires.ftc.teamcode.subsystems

import com.acmerobotics.dashboard.config.Config
import com.arcrobotics.ftclib.command.SubsystemBase
import com.arcrobotics.ftclib.util.Timing
import com.qualcomm.robotcore.hardware.Servo
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.teamcode.states.ClawState
import org.firstinspires.ftc.teamcode.states.WristState
import org.firstinspires.ftc.teamcode.tuning.ArmTuning
import org.firstinspires.ftc.teamcode.tuning.GripTuning
import java.util.concurrent.TimeUnit

@Config
class Grip(var clawServo: Servo, var wristServo: Servo, var telemetry: Telemetry) :
    SubsystemBase() {
        val config = GripTuning

    var clawState: ClawState? = null
    var wristState: WristState? = null
    var clawTimer: Timing.Timer = Timing.Timer(
        config.clawSpeed, TimeUnit.MILLISECONDS
    )
    var wristTimer: Timing.Timer = Timing.Timer(
        config.wristSpeed, TimeUnit.MILLISECONDS
    )

    fun init() {
    }

    fun setClaw(state: ClawState) {
        if (clawState == state) {
            return
        }
        clawState = state
        moveClaw(when (state) {
            ClawState.OPEN -> config.clawOpenPosition
            ClawState.CLOSED -> config.clawClosePosition
        })
    }

    fun setWrist(state: WristState) {
        if (wristState == state) {
            return
        }
        moveWrist(when (state) {
            WristState.UP -> config.wristUpPosition
            WristState.DOWN -> config.wristDownPosition
            WristState.DRIVE -> config.wristDrivePosition
        })
        wristState = state
    }

    fun toggleClaw() {
        if (clawState == ClawState.CLOSED) {
            setClaw(ClawState.OPEN)
        } else {
            setClaw(ClawState.CLOSED)
        }
    }

    fun moveClaw(position: Double) {
        clawTimer.start()
        clawServo.position = position
    }

    fun moveWrist(position: Double) {
        wristTimer.start()
        wristServo.position = position
    }

    fun adjustWrist(change: Double) {
        moveWrist(wristServo.position + change)
    }

    fun hasClawFinished(): Boolean {
        return clawTimer.done()
    }

    fun hasWristFinished(): Boolean {
        return wristTimer.done()
    }

    override fun periodic() {
        telemetry.addData("claw state", clawState)
        telemetry.addData("wrist state", wristState)
    }
}
