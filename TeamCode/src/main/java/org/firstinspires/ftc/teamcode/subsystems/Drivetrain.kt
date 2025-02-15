package org.firstinspires.ftc.teamcode.subsystems

import com.acmerobotics.roadrunner.geometry.Vector2d

import com.arcrobotics.ftclib.command.SubsystemBase
import com.arcrobotics.ftclib.controller.PIDController
import com.qualcomm.robotcore.hardware.DcMotorEx
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.teamcode.math.Angle
import org.firstinspires.ftc.teamcode.math.Angle.norm
import org.firstinspires.ftc.teamcode.subsystems.Odometry.HEADING_PID
import org.firstinspires.ftc.teamcode.tuning.DriveTuning
import kotlin.math.abs
import kotlin.math.max

class Drivetrain(
    val fl: DcMotorEx,
    val fr: DcMotorEx,
    val bl: DcMotorEx,
    val br: DcMotorEx,
    val odometry: Odometry,
    val telemetry: Telemetry
) : SubsystemBase() {
    val config = DriveTuning
    val headingPid = PIDController(HEADING_PID.kP, HEADING_PID.kI, HEADING_PID.kD)

    var hSP = norm(odometry.poseEstimate.heading)
    var pTurn = 0.0

    fun drive(move: Vector2d, turnSpeed: Double) {
        if (config.rotControl) {
            hSP = norm(hSP + (turnSpeed * config.turnSpeed))

            pTurn = headingPid.calculate(odometry.poseEstimate.heading, hSP)
        } else {
            pTurn = turnSpeed * config.turnScale
        }

        var flP = move.x - move.y + pTurn
        var frP = move.x + move.y - pTurn
        var blP = move.x + move.y + pTurn
        var brP = move.x - move.y - pTurn

        val pMax = max(max(abs(flP), abs(blP)), max(abs(frP), abs(brP)))

        if (pMax > 1.0) {
            flP /= pMax
            frP /= pMax
            blP /= pMax
            brP /= pMax
        }

        fl.power = flP
        fr.power = frP
        bl.power = blP
        br.power = brP
    }
}
