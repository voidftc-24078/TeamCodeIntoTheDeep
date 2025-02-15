package org.firstinspires.ftc.teamcode.tuning

import com.acmerobotics.dashboard.config.Config
import java.lang.Math.toRadians

@Config
object DriveTuning {
    @JvmField var turnSpeed = toRadians(0.1)
    @JvmField var rotControl = false
    @JvmField var turnScale = 0.7
}