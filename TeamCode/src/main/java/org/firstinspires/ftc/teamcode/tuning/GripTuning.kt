package org.firstinspires.ftc.teamcode.tuning

import com.acmerobotics.dashboard.config.Config

@Config
object GripTuning {
    @JvmField var clawOpenPosition: Double = 0.2
    @JvmField var clawClosePosition: Double = 0.0
    @JvmField var wristDownPosition: Double = 0.7
    @JvmField var wristUpPosition: Double = 0.6
    @JvmField var wristDrivePosition: Double = 0.5

    // seconds
    @JvmField var wristSpeed: Long = 1000

    // ms
    @JvmField var clawSpeed: Long = 200
}