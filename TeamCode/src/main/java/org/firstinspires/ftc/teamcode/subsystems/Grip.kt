package org.firstinspires.ftc.teamcode.subsystems

import com.acmerobotics.dashboard.config.Config
import com.arcrobotics.ftclib.command.SubsystemBase
import com.arcrobotics.ftclib.util.Timing
import com.qualcomm.robotcore.hardware.Servo
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.teamcode.states.ClawState
import org.firstinspires.ftc.teamcode.states.WristState
import org.firstinspires.ftc.teamcode.tuning.ArmTuning
import java.util.concurrent.TimeUnit

@Config
class Grip(var clawServo: Servo, var wristServo: Servo, var telemetry: Telemetry) :
    SubsystemBase() {
    var clawState: ClawState? = null
    var wristState: WristState? = null
    var clawTimer: Timing.Timer = Timing.Timer(
        clawSpeed, TimeUnit.MILLISECONDS
    )
    var wristTimer: Timing.Timer = Timing.Timer(
        wristSpeed, TimeUnit.MILLISECONDS
    )

    fun init() {
    }

    fun setClaw(state: ClawState) {
        if (clawState == state) {
            return
        }
        clawState = state
        // We can change the value of any variable/constant of FollowerConstants.
        when (state) {
            ClawState.OPEN -> moveClaw(clawOpenPosition)
            ClawState.CLOSED -> moveClaw(clawClosePosition)
        }
    }

    fun setWrist(state: WristState) {
        if (wristState == state) {
            return
        }
        when (state) {
            WristState.UP -> {
//                if (arm.pivotSetpoint <= ArmTuning.pivotHorizontalPosition && !auto) {
//                    return
//                }
                moveWrist(wristUpPosition)
            }

            WristState.DOWN -> moveWrist(wristDownPosition)
            WristState.DRIVE -> moveWrist(wristDrivePosition)
        }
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

    companion object {
        var clawOpenPosition: Double = 0.2
        var clawClosePosition: Double = 0.0
        var wristDownPosition: Double = 0.7
        var wristUpPosition: Double = 0.6
        var wristDrivePosition: Double = 0.5

        // seconds
        var wristSpeed: Long = 1000

        // ms
        var clawSpeed: Long = 200
    }
}
