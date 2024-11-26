package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
//import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.List;
public class Hardware {
    OpMode opMode;
    public Telemetry telemetry;
    public HardwareMap hwMap;

    public Drivetrain drivetrain = new Drivetrain(this);
    public Imu imu = new Imu(this);
    public Arm arm = new Arm(this);

    public Hardware(OpMode opmode) {
        opMode = opmode;
    }

    public boolean autonomous = false;
    public Telemetry.Log log;

    public void init() {
        telemetry = opMode.telemetry;
        telemetry.setMsTransmissionInterval(100);
        log = telemetry.log();
        hwMap = opMode.hardwareMap;
        // show all telemetry in html (good looks)
        List<LynxModule> allHubs = hwMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.HTML);
        telemetry.setAutoClear(true);
        telemetry.addLine("<h3>Hardware</h3>");
        telemetry.addLine("init drivetrain");
        drivetrain.init();
        telemetry.addLine("init imu");
        imu.init();
        telemetry.addLine("init arm");
        arm.init();
    }

}
