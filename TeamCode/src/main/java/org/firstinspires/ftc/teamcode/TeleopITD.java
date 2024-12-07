package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name="TeleopITD")
public class TeleopITD extends BaseTeleOp{
    @Override
    public void runOpMode() {
        double pivotDistance=0;
        super.runOpMode();
        while (opModeIsActive()) {
            drive(-gamepad1.left_stick_x * 1.1, -gamepad1.left_stick_y, gamepad1.right_stick_x * 0.7);
            if (gamepad1.dpad_up) {
                pivotDistance +=0.003;
                //robot.arm.pivot.setPower(0.5);
                movePivot(pivotDistance,0.4);
            } else if (gamepad1.dpad_down) {
                if (pivotDistance >= 0) {
                    pivotDistance -= 0.003;
                }
                movePivot(pivotDistance,0.4);
            } else {
                //pivotDistance=robot.arm.pivot.getCurrentPosition();
            }
            telemetry.addData("pivot distance:",pivotDistance);
            telemetry.update();
        }
    }
}
