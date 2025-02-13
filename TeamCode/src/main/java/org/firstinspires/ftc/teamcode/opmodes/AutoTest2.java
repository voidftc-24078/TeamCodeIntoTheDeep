package org.firstinspires.ftc.teamcode.opmodes;

import static java.lang.Math.toRadians;

import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.acmerobotics.roadrunner.geometry.Vector2d;
import com.acmerobotics.roadrunner.trajectory.Trajectory;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.ParallelCommandGroup;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Commands;
import org.firstinspires.ftc.teamcode.states.Alliance;
import org.firstinspires.ftc.teamcode.states.Side;

@Autonomous(name = "circle field")
public class AutoTest2 extends BaseOpMode {    public double initHeading;
    public Pose2d initPose;
    Commands commands;
    Alliance alliance=Alliance.BLUE;
    Side side= Side.LEFT;
//    public AutoTest2 (
//            Alliance Alliance,
//            Side Side
//    ){
//        alliance = Alliance;
//        side = Side;
//    }
    @Override
    public void initialize() {
        autonomous=true;
        commands = new Commands(driver,slideAdjustSpeed);
        commands.init();
        if (side == Side.LEFT){
            initPose=new Pose2d(36,62,toRadians(270));
        }
        else {
            initPose=new Pose2d(-12,62,toRadians(270));
        }

        robot.odometry.setPoseEstimate(initPose);
//        }
    }

    @Override
    public void start() {
        Pose2d endPose= new Pose2d(0, 56, Math.toRadians(90));
        commands = new Commands(driver,slideAdjustSpeed);
        commandScheduler.schedule(commands.initCommand());

        Trajectory circleField = robot.odometry.trajectoryBuilder(initPose)
                .lineToConstantHeading(new Vector2d(initPose.getX(), -32))
                .splineTo(new Vector2d(-16, -50), Math.toRadians(180))
                .splineTo(new Vector2d(-36, -40), Math.toRadians(90))
                .forward(65)
                .splineToConstantHeading(new Vector2d(0, 56), Math.toRadians(0))
                .build();

        SequentialCommandGroup seq = new SequentialCommandGroup(
                new InstantCommand(()-> robot.odometry.followTrajectory(circleField)),
                commands.waitOdo(),
                new ParallelCommandGroup(
                        commands.intakeCommand(),
                        new InstantCommand(() -> robot.odometry.followTrajectory(
                                robot.odometry.trajectoryBuilder(endPose)
                                        .back(25)
                                        .build()
                        ))
                ),
                commands.waitOdo()
        );

        commandScheduler.schedule(seq);
    }
}
