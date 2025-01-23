package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.acmerobotics.roadrunner.geometry.Vector2d;
import com.acmerobotics.roadrunner.trajectory.Trajectory;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "AutoTest")
public class AutoTest extends BaseOpMode {
    public static double x = 10;
    public static double y = 10;
    Trajectory traj;
    @Override
    public void initialize() {
        robot.autonomous=true;
        traj = robot.odometry.trajectoryBuilder(new Pose2d())
                .splineTo(new Vector2d(x,y), 0)
                .build();
    }

    @Override
    public void start() {
        robot.odometry.followTrajectory(traj);
    }
}
