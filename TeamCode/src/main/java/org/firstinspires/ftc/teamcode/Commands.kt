package org.firstinspires.ftc.teamcode

import com.acmerobotics.roadrunner.geometry.Pose2d
import com.acmerobotics.roadrunner.trajectory.Trajectory
import com.arcrobotics.ftclib.command.CommandBase
import com.arcrobotics.ftclib.command.ConditionalCommand
import com.arcrobotics.ftclib.command.InstantCommand
import com.arcrobotics.ftclib.command.ParallelCommandGroup
import com.arcrobotics.ftclib.command.ScheduleCommand
import com.arcrobotics.ftclib.command.SequentialCommandGroup
import com.arcrobotics.ftclib.command.WaitCommand
import com.arcrobotics.ftclib.command.WaitUntilCommand
import com.arcrobotics.ftclib.gamepad.GamepadEx
import com.arcrobotics.ftclib.gamepad.GamepadKeys
import org.firstinspires.ftc.teamcode.builder.cmd
import org.firstinspires.ftc.teamcode.states.ClawState
import org.firstinspires.ftc.teamcode.states.HighLow
import org.firstinspires.ftc.teamcode.states.PivotState
import org.firstinspires.ftc.teamcode.states.SlideState
import org.firstinspires.ftc.teamcode.states.WristState
import org.firstinspires.ftc.teamcode.subsystems.Arm
import org.firstinspires.ftc.teamcode.subsystems.Grip
import org.firstinspires.ftc.teamcode.trajectorysequence.TrajectorySequence
import org.firstinspires.ftc.teamcode.tuning.ArmTuning
import org.firstinspires.ftc.teamcode.tuning.GripTuning

class Commands (
    val robot: Jeffery,
    val driver: GamepadEx,
    val slideAdjustSpeed: Double
) {
    var specimenToggle: Boolean = true

    val arm: Arm = robot.arm
    val grip: Grip = robot.grip

    fun pivotMove(pos: Double) = cmd {
        onInitialize {
            arm.movePivot(pos)
        }
        isFinished {
            arm.pivotIsFinished()
        }
    }

    fun pivotSet(state: PivotState) = cmd {
        onInitialize {
            arm.setPivot(state)
        }
        isFinished {
            arm.pivotIsFinished()
        }
    }

    fun slideSet(state: SlideState) = cmd {
        onInitialize {
            arm.setSlide(state)
        }
        isFinished {
            arm.slideIsFinished()
        }
    }
    fun slideMove(pos: Double) = cmd {
        onInitialize {
            arm.moveSlide(pos)
        }
        isFinished {
            arm.slideIsFinished()
        }
    }

    fun clawSet(state: ClawState) = cmd {
        onInitialize {
            grip.setClaw(state)
        }
        isFinished {
            grip.hasClawFinished()
        }
    }

    fun openClaw() = clawSet(ClawState.OPEN)
    fun closeClaw() = clawSet(ClawState.CLOSED)

    fun wristSet(state: WristState) = cmd {
        onInitialize {
            grip.setWrist(state)
        }
        isFinished {
            grip.hasWristFinished()
        }
    }

    fun wristUp() = wristSet(WristState.UP)
    fun wristDown() = wristSet(WristState.DOWN)
    fun wristDrive() = wristSet(WristState.DRIVE)


    fun slideAdjustCommand() = InstantCommand({
        val vector =
            driver.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER) - driver.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER)
        robot.arm.adjustSlide(vector * slideAdjustSpeed)
    })

    fun getSpecimen() = SequentialCommandGroup(
        InstantCommand({ specimenToggle = true }),
        ParallelCommandGroup(
            slideSet(SlideState.IN),
            pivotMove(34.0),
            wristDown(),
            openClaw()
        )
    )

    fun getSpecimenAuto() = SequentialCommandGroup(
        InstantCommand({ specimenToggle = true }),
        ParallelCommandGroup(
            slideSet(SlideState.IN),
            pivotMove(31.25),
            wristDown(),
            openClaw()
        )
    )

    fun exitChamber() = InstantCommand({ specimenToggle = true }).andThen(openClaw().raceWith(SequentialCommandGroup(
        pivotMove(31.25),
        slideSet(SlideState.IN)
    )))

    fun toggleSpecimen() = ConditionalCommand(
        depositSpecimen().alongWith(
            InstantCommand({ specimenToggle = false })
        ), hookSpecimen().andThen(getSpecimen())
    ) { specimenToggle }

    fun isBusy(): Boolean {
        return robot.arm.pivotIsFinished()
                && robot.arm.slideIsFinished()
                && robot.grip.hasClawFinished()
                && robot.grip.hasWristFinished()
    }

    fun initCommand() = ParallelCommandGroup(
        pivotSet(PivotState.DOWN),
        slideSet(SlideState.IN),
        wristDown(),
        closeClaw()
    )

    fun initRightCommand() = ParallelCommandGroup(
        pivotSet(PivotState.DOWN),
        slideSet(SlideState.IN),
        wristUp(),
        closeClaw()
    )

    fun goBasket(basket: HighLow) = SequentialCommandGroup(
        // move the pivot and slide to go to the high basket, depositing back
        pivotSet(PivotState.DEPOSITBACK).alongWith(
            ConditionalCommand(
                slideSet(SlideState.HIGHBASKET),
                slideSet(SlideState.LOWBASKET)
            ) { basket == HighLow.HIGH }
        ),
        wristUp()
    )

    fun getDownFromBasketCommand() = SequentialCommandGroup(
        openClaw(),
        wristDown(),
        ParallelCommandGroup(
            closeClaw(),
            pivotSet(PivotState.MIDDLE),
            slideSet(SlideState.IN)
        ),
        pivotSet(PivotState.HORIZONTAL)
    )

    fun intakeCommand() = ParallelCommandGroup(
        pivotSet(PivotState.HORIZONTAL),
        slideSet(SlideState.SUBMERSIBLE),
        closeClaw(),
        wristDown()
    )

    fun pickupCommand() = ParallelCommandGroup(
        pivotSet(PivotState.DOWN),
        slideSet(SlideState.SLIGHTLYOUT),
        wristDown()
    )

    fun waitOdo() = WaitUntilCommand { !robot.odometry.isBusy }

    //    public SequentialCommandGroup closeClaw = new SequentialCommandGroup(
    //            new InstantCommand(() -> robot.grip.setClaw(ClawState.CLOSED)),
    //            new WaitUntilCommand(() -> robot.grip.hasClawFinished())
    //    );
    fun getDown() = SequentialCommandGroup(
        wristDown(),
        InstantCommand({
            robot.grip.setClaw(ClawState.CLOSED)
            robot.arm.setPivot(PivotState.MIDDLE)
            robot.arm.setSlide(SlideState.IN)
        }),
        WaitUntilCommand { robot.arm.slideIsFinished() },
        InstantCommand({
            robot.arm.pivotSetpoint =
                ArmTuning.pivotDownPosition + 2.0
        }),
        WaitUntilCommand { robot.arm.pivotPosition <= ArmTuning.pivotHorizontalPosition }
    )

    fun prepPickup() = ParallelCommandGroup(
        wristDown(),
        openClaw(),
        slideSet(SlideState.SLIGHTLYOUT).raceWith(WaitCommand(500))
    )

    fun depositSpecimen() = SequentialCommandGroup(
        closeClaw(),
//        slideMove(0.25),
        pivotSet(PivotState.UP).alongWith(wristUp())
    )

    fun hookSpecimen() = SequentialCommandGroup(
        slideSet(SlideState.CLIP),
        pivotSet(PivotState.HIGHCHAMBER).raceWith(WaitCommand(500))
    )

    fun hookSpecimenAuto() = pivotMove(87.0).raceWith(WaitCommand(500))

    class FollowTrajectorySequence(val trajectorySequence: TrajectorySequence) :
        CommandBase() {
        private val robot: Jeffery = Jeffery.instance

        override fun initialize() {
            robot.odometry.followTrajectorySequenceAsync(trajectorySequence)
        }

        override fun execute() {
            robot.odometry.update()
        }

        override fun isFinished(): Boolean {
            return !robot.odometry.isBusy
        }
    }

    class FollowTrajectory(val trajectory: Trajectory) :
        CommandBase() {
        private val robot: Jeffery = Jeffery.instance

        override fun initialize() {
            robot.odometry.followTrajectoryAsync(trajectory)
        }

        override fun execute() {
            robot.odometry.update()
        }

        override fun isFinished(): Boolean {
            return !robot.odometry.isBusy
        }
    }

    class Run(val traj: (Pose2d) -> TrajectorySequence): CommandBase() {
        private lateinit var innerCommand: FollowTrajectorySequence

        override fun initialize() {
            // Get the current pose at the moment the command is initialized.
            val currentPose = Jeffery.instance.odometry.poseEstimate
            // Build the trajectory using the lambda.
            val trajectorySequence = traj(currentPose)
            // Create the inner command with the freshly built trajectory.
            innerCommand = FollowTrajectorySequence(trajectorySequence)
            innerCommand.initialize()
        }

        override fun execute() {
            innerCommand.execute()
        }

        override fun end(interrupted: Boolean) {
            innerCommand.end(interrupted)
        }

        override fun isFinished(): Boolean {
            return innerCommand.isFinished()
        }
    }
    
    class RunTraj(val traj: (Pose2d) -> Trajectory): CommandBase() {
        private lateinit var innerCommand: FollowTrajectory

        override fun initialize() {
            // Get the current pose at the moment the command is initialized.
            val currentPose = Jeffery.instance.odometry.poseEstimate
            // Build the trajectory using the lambda.
            val trajectory = traj(currentPose)
            // Create the inner command with the freshly built trajectory.
            innerCommand = FollowTrajectory(trajectory)
            innerCommand.initialize()
        }

        override fun execute() {
            innerCommand.execute()
        }

        override fun end(interrupted: Boolean) {
            innerCommand.end(interrupted)
        }

        override fun isFinished(): Boolean {
            return innerCommand.isFinished()
        }
    }

    fun comeBack() = SequentialCommandGroup(
        InstantCommand({ robot.arm.setPivot(PivotState.DOWN) }),
        WaitUntilCommand { robot.arm.pivotPosition <= ArmTuning.pivotHorizontalPosition + 5.0 },
        openClaw().alongWith(WaitUntilCommand { robot.arm.pivotIsFinished() })
    )
}