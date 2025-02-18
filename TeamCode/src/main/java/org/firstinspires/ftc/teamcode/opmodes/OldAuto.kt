package org.firstinspires.ftc.teamcode.opmodes

import com.acmerobotics.roadrunner.geometry.Pose2d
import com.acmerobotics.roadrunner.geometry.Vector2d
import com.arcrobotics.ftclib.command.InstantCommand
import com.arcrobotics.ftclib.command.ParallelCommandGroup
import com.arcrobotics.ftclib.command.SequentialCommandGroup
import com.arcrobotics.ftclib.command.WaitCommand
import com.arcrobotics.ftclib.command.WaitUntilCommand
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import org.firstinspires.ftc.teamcode.Commands
import org.firstinspires.ftc.teamcode.Commands.FollowTrajectorySequence
import org.firstinspires.ftc.teamcode.drive.DriveConstants
import org.firstinspires.ftc.teamcode.states.Alliance
import org.firstinspires.ftc.teamcode.states.ClawState
import org.firstinspires.ftc.teamcode.states.HighLow
import org.firstinspires.ftc.teamcode.states.PivotState
import org.firstinspires.ftc.teamcode.states.Side
import org.firstinspires.ftc.teamcode.states.SlideState
import org.firstinspires.ftc.teamcode.states.WristState
import org.firstinspires.ftc.teamcode.subsystems.Odometry
import org.firstinspires.ftc.teamcode.tuning.ArmTuning

@Autonomous(name = "Old Auto Left")
class OldAuto() : BaseOpMode() {
    val initPose = Pose2d(35.5, 60.0, Math.toRadians(270.0))
    var commands: Commands? = null
    override fun initialize() {
        robot.auto = true
        commands = Commands(robot, driver, config.slideAdjustSpeed)
        robot.odometry.poseEstimate = initPose
    }

    override fun start() {
        commands = Commands(robot, driver, config.slideAdjustSpeed)
        commandScheduler.schedule(commands!!.initCommand())

        val backFacingBasket = Pose2d(52.0, 52.0, Math.toRadians(225.0))
        val firstSamplePos = Vector2d(50.0, 35.0)
        val secondSamplePos = Vector2d(
            firstSamplePos.x + 9.5,
            firstSamplePos.y
        )
        val chamberPos = Vector2d(0.0, 32.0)
        val aboveFirstSamplePos = Vector2d(firstSamplePos.x, 40.0)
        val infrontOfParkPose = Pose2d(55.0, 8.0, Math.toRadians(0.0))
        val forwardDir = Math.toRadians(270.0)
        //        TrajectorySequence goToChamber = robot.odometry.trajectorySequenceBuilder(initPose)
//                .setAccelConstraint(Odometry.getAccelerationConstraint(40.0))
//                .splineTo(chamberPos,forwardDir)
//                .build();
        val getFirstSampleSpline = robot.odometry.trajectorySequenceBuilder(initPose)
            .splineTo(firstSamplePos, forwardDir)
            .build()
        val getFirstSample = robot.odometry.trajectorySequenceBuilder(initPose) // get first sample
            .setAccelConstraint(Odometry.getAccelerationConstraint(50.0))
            .strafeTo(Vector2d(56.0, initPose!!.y - 2))
            .resetAccelConstraint()
            .strafeRight(8.0)
            .strafeTo(firstSamplePos)
            .build()
        val toHighBasket = robot.odometry.trajectorySequenceBuilder(
            Pose2d(
                firstSamplePos,
                forwardDir
            )
        ) // goto high basket
            .lineToSplineHeading(backFacingBasket)
            .build()
        val getNextSample =
            robot.odometry.trajectorySequenceBuilder(backFacingBasket) // get another sample
                .lineToSplineHeading(
                    Pose2d(
                        secondSamplePos.x,
                        backFacingBasket.y - 5,
                        forwardDir
                    )
                )
                .setAccelConstraint(Odometry.getAccelerationConstraint(22.0))
                .setVelConstraint(
                    Odometry.getVelocityConstraint(
                        20.0,
                        DriveConstants.MAX_ANG_VEL,
                        DriveConstants.TRACK_WIDTH
                    )
                )
                .lineToConstantHeading(secondSamplePos)
                .resetConstraints()
                .build()

        //                        .lineToSplineHeading(new Pose2d(50,12,Math.toRadians(0)))
//                        .forward(5)
//                        .strafeLeft(40)
//        goToFirstBlueSample = robot.odometry.trajectoryBuilder(backFacingBasket)
//                // get first blue sample
//                .lineToSplineHeading(inFrontOfFirstBlueSample)
//                .build();
//
//        giveSampleToHumanPlayer = robot.odometry.trajectorySequenceBuilder(new Pose2d(
//                inFrontOfFirstBlueSample.getX(),
//                inFrontOfFirstBlueSample.getY()-2,
//                inFrontOfFirstBlueSample.getHeading()))
//                // give to human player
//                .lineToSplineHeading(inFrontOfHumanPlayer)
//                .back(15)
//                .build();
//        getSpecimenFromHumanPlayer = robot.odometry.trajectoryBuilder(new Pose2d(
//                inFrontOfHumanPlayer.getX(),
//                inFrontOfHumanPlayer.getY()-15,
//                inFrontOfHumanPlayer.getHeading()
//                ))
//                // get specimen
//                .forward(15)
//                .build();
//        hangSpecimen = robot.odometry.trajectorySequenceBuilder(inFrontOfHumanPlayer)
//                // hang specimen
//                .lineToSplineHeading(firstSpecimenPose)
//                .forward(5)
//                .back(5)

        //                .lineToSplineHeading(new Pose2d(-58,40,Math.toRadians(270)))
//
//                .lineToSplineHeading(new Pose2d(-52,55,Math.toRadians(90)))
//                .back(15)
//                .forward(15)
//                .lineToSplineHeading(new Pose2d(-2,40,Math.toRadians(270)))
//                .forward(5)
//                .back(5)
//                .build();
        val park = robot.odometry.trajectorySequenceBuilder(backFacingBasket) // park
            //                .setAccelConstraint(Odometry.getAccelerationConstraint(22.0))
            //                .setVelConstraint(Odometry.getVelocityConstraint(50.0, DriveConstants.MAX_ANG_VEL, DriveConstants.TRACK_WIDTH))
            .lineToSplineHeading(infrontOfParkPose) //                .resetConstraints()
            .back(32.0)
            .build()

        val highBasket = ParallelCommandGroup(
            commands!!.goBasket(HighLow.HIGH),
            FollowTrajectorySequence(toHighBasket)
        )

        val seq = SequentialCommandGroup(
            ParallelCommandGroup(
                FollowTrajectorySequence(getFirstSample),
                commands!!.prepPickup()
            ),
            commands!!.closeClaw(),
            highBasket,
            commands!!.openClaw(),
            InstantCommand({ robot.grip.setWrist(WristState.DOWN) }),
            WaitUntilCommand { robot.grip.hasWristFinished() },
            InstantCommand({
                robot.grip.setClaw(ClawState.CLOSED)
                robot.arm.setPivot(PivotState.MIDDLE)
                robot.arm.moveSlide(2.5)
            }),
            WaitCommand(500),
            ParallelCommandGroup(
                SequentialCommandGroup(
                    WaitUntilCommand { robot.arm.slideIsFinished() },
                    InstantCommand({ robot.arm.setPivot(PivotState.DOWN) }),
                    WaitUntilCommand { robot.arm.pivotPosition <= ArmTuning.pivotHorizontalPosition + 5.0 },
                    InstantCommand({ robot.grip.setClaw(ClawState.OPEN) }),
                    WaitUntilCommand { robot.arm.pivotIsFinished() }
                ),
                FollowTrajectorySequence(getNextSample)
            ),
            commands!!.closeClaw(),
            highBasket,  //                commands.openClaw,
            commands!!.openClaw(),
            InstantCommand({ robot.grip.setWrist(WristState.DOWN) }),
            WaitUntilCommand { robot.grip.hasWristFinished() },
            InstantCommand({
                robot.grip.setClaw(ClawState.CLOSED)
                robot.arm.setPivot(PivotState.MIDDLE)
                robot.arm.setSlide(SlideState.IN)
            }),
            WaitUntilCommand { robot.arm.slideIsFinished() },
            FollowTrajectorySequence(park),
            InstantCommand({ robot.arm.movePivot(ArmTuning.pivotUpPosition - 2.0) }) //                commands.openClaw,
            //                new InstantCommand(() -> robot.odometry.followTrajectory(goToFirstBlueSample)),
            //                new WaitCommand(2000),
            //                new InstantCommand(() -> robot.grip.setWrist(WristState.DOWN)),
            //                commands.waitOdo,
            //                closeClaw,
            //                new RunCommand(() -> robot.odometry.followTrajectorySequence(giveSampleToHumanPlayer)),
            //                new InstantCommand(() -> robot.grip.setClaw(ClawState.OPEN)),
            //                new WaitUntilCommand(() -> robot.grip.hasClawFinished()),
            //                new InstantCommand(() -> robot.odometry.followTrajectory(robot.odometry.trajectoryBuilder(inFrontOfHumanPlayer).back(15).build())),
            //                commands.waitOdo,
            //                new WaitCommand(5000),
            //                new InstantCommand(() -> robot.odometry.followTrajectory(getSpecimenFromHumanPlayer)),
            //                commands.waitOdo,
            //                new InstantCommand(() -> robot.grip.setClaw(ClawState.CLOSED)),
            //                new WaitUntilCommand(() -> robot.grip.hasClawFinished()),
            //                new InstantCommand(() -> robot.odometry.followTrajectorySequence(hangSpecimen)),
            //                commands.waitOdo,
            //                new InstantCommand(() -> robot.arm.setPivot(PivotState.DEPOSITBACK)),
            //                new WaitUntilCommand(() -> robot.arm.pivotIsFinished)

        )

        telemetry.addLine("hello!!")

        commandScheduler.schedule(seq)
    }

    override fun periodic() {
        val poseEstimate = robot.odometry.poseEstimate
        telemetry.addData("x", poseEstimate.x)
        telemetry.addData("y", poseEstimate.y)
        telemetry.addData("heading", poseEstimate.heading)
    }
}

