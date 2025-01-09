package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name="TeleopITD")
public class TeleopITD extends BaseTeleOp{

    @Override
    public void runOpMode() {
        double pivotDistance=0;
        double slidePosition=0;
        final double pivotSensitivity = 0.002;
        final double slideSensitivity = 0.01;
        final double SLIDE_MAX = 5.5;
        super.runOpMode();
        while (opModeIsActive()) {
            drive(-gamepad1.left_stick_x * 1.1, -gamepad1.left_stick_y, gamepad1.right_stick_x * 0.7);
            if (gamepad1.dpad_up) {
                pivotDistance += pivotSensitivity;
                //robot.arm.pivot.setPower(0.5);
                robot.arm.movePivot(pivotDistance,0.4);
            } else if (gamepad1.dpad_down) {
                if (pivotDistance >= 0) {
                    pivotDistance -= pivotSensitivity;
                }
                robot.arm.movePivot(pivotDistance,0.4);
            } else {
                //pivotDistance=robot.arm.pivot.getCurrentPosition();
            }
            double slidePower=-gamepad1.left_trigger+gamepad1.right_trigger;
            if(((slidePower>0 && slidePosition<=0)||(slidePosition<=SLIDE_MAX&&slidePosition>0)||(slidePosition>=SLIDE_MAX && slidePower<0))&&slidePower!=0) {
                telemetry.addData("slide power:",slidePower);
                slidePosition += slideSensitivity * slidePower;
                robot.arm.moveSlide(slidePosition,Math.signum(slidePower));
            } else {
                robot.arm.slide.setPower(0);
            }
            //robot.arm.slide.setPower(slidePower);
            if(gamepad1.a) {

            }

            telemetry.addData("slide position:",slidePosition);
            telemetry.addData("slide currentPosition:",robot.arm.slide.getCurrentPosition());
            telemetry.addData("pivot distance:",pivotDistance);
            telemetry.update();
        }
    }
}
