package org.firstinspires.ftc.teamcode.tuning

import com.acmerobotics.dashboard.config.Config

@Config
object ArmTuning {
    @JvmField var pivotDownPosition: Double = 0.0
    @JvmField var pivotUpPosition: Double = 115.0
    @JvmField var slideOutPosition: Double = 19.8
    @JvmField var slideInPosition: Double = 0.0

    @JvmField var slideHighBasketPosition: Double = slideOutPosition
    @JvmField var slideLowBasketPosition: Double = 0.0
    @JvmField var slideHighChamberPosition: Double = 0.0
    @JvmField var slideLowChamberPosition: Double = 0.0
    @JvmField var slideSubmersiblePosition: Double = 0.0
    @JvmField var slideSlightlyOutPosition: Double = 2.5
    @JvmField var slideClipPos: Double = 2.5
    @JvmField var slideSubmersibleMaxPosition: Double = 17.8
    @JvmField var pivotDepositBackPosition: Double = pivotUpPosition - 8.0
    @JvmField var pivotDepositFrontPosition: Double = 88.6
    @JvmField var pivotMiddlePosition: Double = 90.0
    @JvmField var pivotHorizontalPosition: Double = 20.0
    @JvmField var pivotHighChamberPosition: Double = 48.0

    @JvmField var pivotTolerance: Double = 5.0
    @JvmField var slideTolerance: Double = 5.0
}