package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.arcrobotics.ftclib.command.Command;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.RepeatCommand;
import com.arcrobotics.ftclib.command.button.Button;
import com.arcrobotics.ftclib.command.button.GamepadButton;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.arcrobotics.ftclib.command.CommandBase;

import org.firstinspires.ftc.teamcode.states.WristState;

@TeleOp(name="TeleopITD")
public class TeleopITD extends BaseOpMode {

    @Config
    public static class Tuning {
        public static double pivotDownPosition = 0.0;
        public static double pivotUpPosition = 0.0;
        public static double slideOutPosition = 20.8;
        public static double slideInPosition = 0.0;
    }

    @Override
    public void initialize() {
        Button pivotDown = new GamepadButton(driver, GamepadKeys.Button.DPAD_DOWN);
        Button pivotUp = new GamepadButton(driver, GamepadKeys.Button.DPAD_UP);
        Button toggleClaw = new GamepadButton(driver, GamepadKeys.Button.X);
        Button aButton = new GamepadButton(driver, GamepadKeys.Button.A);
        Button bButton = new GamepadButton(driver, GamepadKeys.Button.B);
        Button yButton = new GamepadButton(driver, GamepadKeys.Button.Y);
        robot=new Jeffery(this);
        robot.init();
        double pivotDistance = 0;
        double slidePosition = 0;
        final double pivotSensitivity = 0.002;
        final double slideSensitivity = 0.01;
        final double SLIDE_MAX = 5.5;
//        togglePivot.whenPressed(new InstantCommand(() -> {
//            if(robot.arm.pivotPid.getSetPoint() == Tuning.pivotUpPosition) {
//                robot.arm.movePivot(Tuning.pivotDownPosition);
//            } else {
//                robot.arm.movePivot(Tuning.pivotUpPosition);
//            }
//        }));
//        toggleSlide.whenPressed(new InstantCommand(() -> {
//            if(robot.arm.slidePid.getSetPoint() == Tuning.slideInPosition) {
//                robot.arm.moveSlide(Tuning.slideOutPosition);
//            } else {
//                robot.arm.moveSlide(Tuning.slideInPosition);
//            }
//        }));
        pivotUp.whenHeld(new RepeatCommand(new InstantCommand(() -> {
            robot.arm.adjustPivot(pivotAdjustSpeed);
        })));
        pivotDown.whenHeld(new RepeatCommand(new InstantCommand(() -> {
            robot.arm.adjustPivot(-pivotAdjustSpeed);
        })));
        Command slideAdjustCommand = new SlideAdjustCommand();
        toggleClaw.toggleWhenActive(new InstantCommand(()->{
            robot.grip.toggleClaw();
        }));
        aButton.whenPressed(new InstantCommand(() -> {
            robot.grip.setWrist(WristState.UP);
        }));
        bButton.whenPressed(new InstantCommand(() -> {
            robot.grip.setWrist(WristState.INTAKE);
        }));
        yButton.whenPressed(new InstantCommand(()->{
            robot.grip.setWrist(WristState.DEPOSIT);
        }));
        commandScheduler.schedule(new RepeatCommand(slideAdjustCommand));
//
//        })));
    }
    public class SlideAdjustCommand extends InstantCommand {
        @Override
        public void initialize(){
            double vector = driver.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER) - driver.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER);
            robot.arm.adjustSlide(vector*slideAdjustSpeed);
        }
    }

    //        while (opModeIsActive()) {
//            drive(-gamepad1.left_stick_x * 1.1, -gamepad1.left_stick_y, gamepad1.right_stick_x * 0.7);
//            if (gamepad1.dpad_up) {
//                pivotDistance += pivotSensitivity;
//                //robot.arm.pivot.setPower(0.5);
//                robot.arm.movePivot(pivotDistance,0.4);
//            } else if (gamepad1.dpad_down) {
//                if (pivotDistance >= 0) {
//                    pivotDistance -= pivotSensitivity;
//                }
//                robot.arm.movePivot(pivotDistance,0.4);
//            } else {
//                //pivotDistance=robot.arm.pivot.getCurrentPosition();
//            }
//            double slidePower=-gamepad1.left_trigger+gamepad1.right_trigger;
//            if(((slidePower>0 && slidePosition<=0)||(slidePosition<=SLIDE_MAX&&slidePosition>0)||(slidePosition>=SLIDE_MAX && slidePower<0))&&slidePower!=0) {
//                telemetry.addData("slide power:",slidePower);
//                slidePosition += slideSensitivity * slidePower;
//                robot.arm.moveSlide(slidePosition,Math.signum(slidePower));
//            } else {
//                robot.arm.slide.setPower(0);
//            }
//            //robot.arm.slide.setPower(slidePower);
//            if(gamepad1.a) {
//
//            }
//
//            telemetry.addData("slide position:",slidePosition);
//            telemetry.addData("slide currentPosition:",robot.arm.slide.getCurrentPosition());
//            telemetry.addData("pivot distance:",pivotDistance);
//            telemetry.update();
//        }
    @Override
    public void periodic() {
        drive(-driver.getLeftX()*2, driver.getLeftY(), driver.getRightX() * 0.7);
    }
}