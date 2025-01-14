package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.JavaUtil;
import org.firstinspires.ftc.robotcore.external.Telemetry;

@Disabled
@TeleOp(name="DO NOT USE!!! TELEOP BASE LIBRARY !!!!")
public class BaseOpMode extends OpMode {
    public static double pivotAdjustSpeed = 0.2;
    public static double slideAdjustSpeed = 0.05;
    private ElapsedTime runtime = new ElapsedTime();
    Jeffery robot;
    ElapsedTime time = new ElapsedTime();

    CommandScheduler commandScheduler;
    public GamepadEx driver;

    public void initialize() {

    }

    @Override
    public void init() {
        driver = new GamepadEx(gamepad1);

        CommandScheduler.getInstance().reset();
        commandScheduler = CommandScheduler.getInstance();

        this.telemetry = new MultipleTelemetry(FtcDashboard.getInstance().getTelemetry(), telemetry);

        time.reset();
        initialize();
    }

    public void driveBasic(float speed) {
        robot.drivetrain.fl.setPower(speed);
        robot.drivetrain.fr.setPower(speed);
        robot.drivetrain.bl.setPower(speed);
        robot.drivetrain.br.setPower(speed);
    }

//    @SuppressLint("DefaultLocale")
//    public void log(String str) {
//        str = String.format("[%.2f s]:", time.seconds()) + str;
//        System.out.println("!!!!! TELEOP LOG: !!!!!: " + str);
//        robot.log.add(str);
//    }

    public void drive(double x,double y,double rx) {
        double denominator = JavaUtil.maxOfList(JavaUtil.createListWith(JavaUtil.sumOfList(JavaUtil.createListWith(Math.abs(y), Math.abs(x), Math.abs(rx))), 1));
        robot.drivetrain.fl.setPower(((y - x) - rx) / denominator);
        robot.drivetrain.fr.setPower((y + x + rx) / denominator);
        robot.drivetrain.bl.setPower(((y + x) - rx) / denominator);
        robot.drivetrain.br.setPower(((y - x) + rx) / denominator);
    }

    public void periodic() {

    }

    @Override
    public void loop() {
        commandScheduler.run();
        periodic();
    }
}
