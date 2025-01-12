package org.firstinspires.ftc.teamcode.subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Jeffery;

/**
 * This file contains a class to interface with the IMU.
 */

public class Imu extends SubsystemBase {
    private Telemetry telemetry;
    private Telemetry.Item headingTelemetry;
    private IMU imu;

    double heading = 0;

    public Imu(
            IMU IMU,
            Telemetry Telemetry
    ) {
        imu=IMU;
        telemetry=Telemetry;
    }

    public void init()    {
        headingTelemetry = telemetry.addData("LAST IMU Heading (Deg)", 0);
        // TODO: check if these are actually correct
        RevHubOrientationOnRobot.LogoFacingDirection logoDirection = RevHubOrientationOnRobot.LogoFacingDirection.LEFT;
        RevHubOrientationOnRobot.UsbFacingDirection  usbDirection  = RevHubOrientationOnRobot.UsbFacingDirection.UP;
        RevHubOrientationOnRobot orientationOnRobot = new RevHubOrientationOnRobot(logoDirection, usbDirection);
        imu.initialize(new IMU.Parameters(orientationOnRobot));
        resetHeading();
    }

    public double getHeading() {
        double heading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        headingTelemetry.setValue(Math.toDegrees(heading));
        return heading;
    }

    public void resetHeading() {
        imu.resetYaw();
    }
}
