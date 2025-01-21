package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.arcrobotics.ftclib.command.Command;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.RepeatCommand;
import com.arcrobotics.ftclib.command.RunCommand;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.command.WaitUntilCommand;
import com.arcrobotics.ftclib.command.button.Button;
import com.arcrobotics.ftclib.command.button.GamepadButton;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.arcrobotics.ftclib.command.CommandBase;

import org.firstinspires.ftc.teamcode.states.ClawState;
import org.firstinspires.ftc.teamcode.states.PivotState;
import org.firstinspires.ftc.teamcode.states.SlideState;
import org.firstinspires.ftc.teamcode.states.WristState;

@TeleOp(name="TeleopITD")
public class TeleopITD extends BaseOpMode {

    @Override
    public void initialize() {
        Button dpadDown = new GamepadButton(driver, GamepadKeys.Button.DPAD_DOWN);
        Button dpadUp = new GamepadButton(driver, GamepadKeys.Button.DPAD_UP);
        Button xButton = new GamepadButton(driver, GamepadKeys.Button.X);
        Button aButton = new GamepadButton(driver, GamepadKeys.Button.A);
        Button bButton = new GamepadButton(driver, GamepadKeys.Button.B);
        Button yButton = new GamepadButton(driver, GamepadKeys.Button.Y);
        Button rb = new GamepadButton(driver, GamepadKeys.Button.RIGHT_BUMPER);
        Button lb = new GamepadButton(driver, GamepadKeys.Button.LEFT_BUMPER);
        Button select = new GamepadButton(driver, GamepadKeys.Button.BACK);
        robot=new Jeffery(this);
        robot.init();
        double pivotDistance = 0;
        double slidePosition = 0;
        final double pivotSensitivity = 0.002;
        final double slideSensitivity = 0.01;
        final double SLIDE_MAX = 5.5;
        Command slideAdjustCommand = new SlideAdjustCommand();
        Command initCommand = new InitCommand();
        commandScheduler.schedule(initCommand);
        aButton.toggleWhenActive(
            new InstantCommand(() -> {
                robot.grip.setWrist(WristState.UP);
            }),
            new InstantCommand(()->{
                robot.grip.setWrist(WristState.DOWN);
            })
        );
        dpadUp.whenHeld(new RepeatCommand(new InstantCommand(() -> {
            robot.arm.adjustPivot(pivotAdjustSpeed);
        })));
        dpadDown.whenHeld(new RepeatCommand(new InstantCommand(() -> {
            robot.arm.adjustPivot(-pivotAdjustSpeed);
        })));
        rb.toggleWhenActive(new InstantCommand(()->{
            robot.grip.toggleClaw();
        }));
        lb.toggleWhenActive(
                // go up
                new SequentialCommandGroup(
                    new InstantCommand(() -> {
                        // move the pivot and slide to go to the high basket, depositing back
                        robot.arm.setPivot(PivotState.DEPOSITBACK);
                        robot.arm.setSlide(SlideState.HIGHBASKET);
                }), new WaitUntilCommand(() -> robot.arm.slideIsFinished),
                    new InstantCommand(() -> {
                        // move wrist to UP position when the slide has finished moving
                        robot.grip.setWrist(WristState.UP);
                })),
                // go down
                new SequentialCommandGroup(
                    new InstantCommand(() -> {
                        robot.grip.setClaw(ClawState.OPEN);
                    }),
                    new WaitUntilCommand(() -> robot.grip.hasClawFinished()),
                    new InstantCommand(() -> {
                        robot.grip.setWrist(WristState.DOWN);
                    }),
                    new WaitUntilCommand(()-> robot.grip.hasWristFinished()),
                    new InstantCommand(() -> {
                        robot.grip.setClaw(ClawState.CLOSED);
                        robot.arm.setPivot(PivotState.MIDDLE);
                        robot.arm.setSlide(SlideState.IN);
                    }),
                    new WaitUntilCommand(() -> robot.arm.slideIsFinished),
                    new InstantCommand(()->{
                        robot.arm.setPivot(PivotState.HORIZONTAL);
                    })
        ));
        xButton.whenPressed(
                new InstantCommand(() -> {
                    robot.arm.setPivot(PivotState.HORIZONTAL);
                    robot.arm.setSlide(SlideState.SUBMERSIBLE);
//                    robot.grip.setClaw(ClawState.OPEN);
                    robot.grip.setWrist(WristState.DOWN);
                })
        );
        yButton.whenPressed(initCommand);
        select.whenPressed(new InstantCommand(()->
        {
            robot.arm.setPivot(PivotState.DOWN);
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

    public class InitCommand extends InstantCommand {
        @Override
        public void initialize(){
            robot.arm.setPivot(PivotState.DOWN);
            robot.arm.setSlide(SlideState.IN);
            robot.grip.setWrist(WristState.DOWN);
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
        drive(-gamepad1.left_stick_x * 1.1, -gamepad1.left_stick_y, gamepad1.right_stick_x * 0.7);
    }
}