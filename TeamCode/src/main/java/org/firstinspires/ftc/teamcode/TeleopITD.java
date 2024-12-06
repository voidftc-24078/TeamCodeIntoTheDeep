package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name="TeleopITD")
public class TeleopITD extends BaseTeleOp{
    @Override
    public void runOpMode() {
        super.runOpMode();
        while (opModeIsActive()) {
            drive(gamepad1.left_stick_x * 1.1, -gamepad1.left_stick_y, gamepad1.right_stick_x * 0.7);
            if (gamepad1.dpad_up) {
                robot.arm.pivot.setPower(0.5);
            } else if (gamepad1.dpad_down) {
                robot.arm.pivot.setPower(-0.3);
            } else {
                robot.arm.pivot.setPower(0);
            }
        }
    }
}
