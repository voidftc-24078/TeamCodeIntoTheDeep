package org.firstinspires.ftc.teamcode.subsystems

import android.transition.Slide
import com.acmerobotics.dashboard.config.Config
import com.arcrobotics.ftclib.command.InstantCommand
import com.arcrobotics.ftclib.command.SequentialCommandGroup
import com.arcrobotics.ftclib.command.SubsystemBase
import com.arcrobotics.ftclib.command.WaitUntilCommand
import com.arcrobotics.ftclib.controller.PIDController
import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.Servo
import com.qualcomm.robotcore.hardware.TouchSensor
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.teamcode.states.PivotState
import org.firstinspires.ftc.teamcode.states.SlideState
import kotlin.math.abs

@Config
class Arm(// create arm object and initialize it.
    var slide: DcMotorEx,
    var pivot: DcMotorEx,
    private val telemetry: Telemetry,
    var endStop: TouchSensor
) : SubsystemBase() {
    var pivotOffset: Double = 0.0
    var isEnabled: Boolean = true

    var pivotState: PivotState? = null
    var slideState: SlideState? = null

    var slidePosition: Double = 0.0
    var pivotPosition: Double = 0.0

    var spoolDiameter: Double = 1.50394 // 3421-0014-0060 diameter [in]

    @Config
    object SlidePidCoefficients {
        var p: Double = 0.8
        var i: Double = 0.0
        var d: Double = 0.0
    }

    @Config
    object PivotPidCoefficients {
        var p: Double = 0.08
        var i: Double = 0.0
        var d: Double = 0.0
    }

    var slidePid: PIDController =
        PIDController(SlidePidCoefficients.p, SlidePidCoefficients.i, SlidePidCoefficients.d)
    var pivotPid: PIDController =
        PIDController(PivotPidCoefficients.p, PivotPidCoefficients.i, PivotPidCoefficients.d)

    @JvmField
    var pivotSetpoint: Double = 0.0
    var slideSetpoint: Double = 0.0

    fun resetArm() = SequentialCommandGroup(
        InstantCommand({
            isEnabled = false
            pivot.power = -1.0
        }),
        WaitUntilCommand { endStop.isPressed },
        InstantCommand({
            pivotOffset = pivot.currentPosition.toDouble()
            pivot.power = 0.0
            isEnabled = true
        })
    )

    fun init() {
        slide.power = 0.0
        pivot.power = 0.0
        slidePid.reset()
        pivotPid.reset()
        slide.mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
        pivot.mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
    }

    fun setPivot(state: PivotState) {
        pivotState = state
        pivotSetpoint = when (state) {
            PivotState.DOWN -> pivotDownPosition
            PivotState.DEPOSITBACK -> pivotDepositBackPosition
            PivotState.DEPOSITFRONT -> pivotDepositFrontPosition
            PivotState.MIDDLE -> pivotMiddlePosition
            PivotState.HORIZONTAL -> pivotHorizontalPosition
            PivotState.HIGHCHAMBER -> pivotHighChamberPosition
            PivotState.UP -> pivotUpPosition
        }
    }

    fun setSlide(state: SlideState) {
        slideState = state
        slideSetpoint = when (state) {
            SlideState.IN -> slideInPosition
            SlideState.LOWBASKET -> slideLowBasketPosition
            SlideState.HIGHBASKET -> slideHighBasketPosition
            SlideState.LOWCHAMBER -> slideLowChamberPosition
            SlideState.HIGHCHAMBER -> slideHighChamberPosition
            SlideState.SUBMERSIBLE -> slideSubmersiblePosition
            SlideState.SLIGHTLYOUT -> slideSlightlyOutPosition
        }
    }

    /**
     * Moves the slide; setting the pid controller target
     *
     * @param position Slide position in inches
     */
    fun moveSlide(position: Double) {
        slideSetpoint = position
    }

    /**
     * Moves the pivot; setting the pid controller target
     *
     * @param degrees Amount to move in degrees
     */
    fun movePivot(degrees: Double) {
        pivotSetpoint = degrees
    }

    fun adjustPivot(change: Double) {
        if (pivotSetpoint + change in pivotDownPosition..pivotUpPosition) {
            pivotSetpoint += change
        } else {
            telemetry.addLine("can't move pivot any further :P")
        }
    }

    fun adjustSlide(change: Double) {
        if (slideSetpoint + change in slideInPosition..slideOutPosition) {
            if (pivotSetpoint <= pivotMiddlePosition && slideSetpoint + change >= slideSubmersibleMaxPosition) {
                return
            }
            slideSetpoint += change
        } else {
            telemetry.addLine("can't move slide any further :P")
        }
    }

    fun slideIsFinished(): Boolean = abs(pivotPid.positionError) <= pivotTolerance
    fun pivotIsFinished(): Boolean = abs(slidePid.positionError) <= slideTolerance

    override fun periodic() {
        val slideTicks = -slide.currentPosition.toDouble()
        // unwrap the spool to get extension position to compare to
        // circumference of a circle is pi*diameter
        slidePosition = (slideTicks / 1425.1) * spoolDiameter * Math.PI // [inches]
        slide.power = slidePid.calculate(slidePosition, slideSetpoint)
        val pivotTicks = pivot.currentPosition - pivotOffset
        // get pivot position in degrees; also multiplying by 5 because 100:20 (5:1) ratio on the pivot gearbox.
        pivotPosition = ((pivotTicks / 2786.2) / 5.0) * 360.0 // [degrees]

        if (isEnabled) {
            pivot.power = pivotPid.calculate(pivotPosition, pivotSetpoint)
        }

        telemetry.addData("pivot state", pivotState)
        telemetry.addData("slide state", slideState)
        telemetry.addData("pivot setpoint", pivotSetpoint)
        telemetry.addData("slide setpoint", slideSetpoint)
        telemetry.addData("slide ticks", slideTicks)
        telemetry.addData("slide position", slidePosition)
        telemetry.addData("pivot ticks", pivotTicks)
        telemetry.addData("pivot position", pivotPosition)
        telemetry.addData("pivotIsFinished", pivotIsFinished())
        telemetry.addData("slideIsFinished", slideIsFinished())
        telemetry.addData("pivot offset", pivotOffset)
    }

    companion object {
        var pivotDownPosition: Double = 0.0
        var pivotUpPosition: Double = 115.0
        var slideOutPosition: Double = 19.8
        var slideInPosition: Double = 0.0

        var slideHighBasketPosition: Double = slideOutPosition
        var slideLowBasketPosition: Double = 0.0
        var slideHighChamberPosition: Double = 0.0
        var slideLowChamberPosition: Double = 0.0
        var slideSubmersiblePosition: Double = 0.0
        var slideSlightlyOutPosition: Double = 2.5
        var slideSubmersibleMaxPosition: Double = 17.8
        var pivotDepositBackPosition: Double = pivotUpPosition - 8.0
        var pivotDepositFrontPosition: Double = 88.6
        var pivotMiddlePosition: Double = 90.0
        @JvmField
        var pivotHorizontalPosition: Double = 20.0
        var pivotHighChamberPosition: Double = 48.0

        var pivotTolerance: Double = 1.0
        var slideTolerance: Double = 2.0
    }
}
