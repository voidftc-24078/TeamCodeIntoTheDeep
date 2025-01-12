package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;

//import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.JavaUtil;
import org.firstinspires.ftc.robotcore.external.Telemetry;

@Disabled
@TeleOp(name="DO NOT USE!!! TELEOP BASE LIBRARY !!!!")
public class BaseOpMode extends OpMode {
    private ElapsedTime runtime = new ElapsedTime();
    Jeffery robot = new Jeffery(this);
    ElapsedTime time = new ElapsedTime();

    Telemetry.Item status;

    private Telemetry.Item teleopEncoderLog = null;

    public static final double DRIVE_SPEED = 1900;

    public double armDoEncode = 0;

    CommandScheduler commandScheduler;
    public Telemetry telemetry;

    public GamepadEx driver = new GamepadEx(gamepad1);

    public void initialize() {

    }

    @Override
    public void init() {
        CommandScheduler.getInstance().reset();
        commandScheduler = CommandScheduler.getInstance();
        this.telemetry = new MultipleTelemetry(FtcDashboard.getInstance().getTelemetry(), telemetry);
        time.reset();
        robot.init();
        telemetry.addLine("READY");
        telemetry.update();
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

    public void debug(String message){
        super.telemetry.addLine(message);
        super.telemetry.update();
    }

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
