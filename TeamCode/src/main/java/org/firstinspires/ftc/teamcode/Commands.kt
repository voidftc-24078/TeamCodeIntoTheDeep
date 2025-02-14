package org.firstinspires.ftc.teamcode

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
import org.firstinspires.ftc.teamcode.states.ClawState
import org.firstinspires.ftc.teamcode.states.HighLow
import org.firstinspires.ftc.teamcode.states.PivotState
import org.firstinspires.ftc.teamcode.states.SlideState
import org.firstinspires.ftc.teamcode.states.WristState
import org.firstinspires.ftc.teamcode.subsystems.Arm
import org.firstinspires.ftc.teamcode.subsystems.Grip
import org.firstinspires.ftc.teamcode.trajectorysequence.TrajectorySequence
import org.firstinspires.ftc.teamcode.tuning.ArmTuning

class Commands (
    val robot: Jeffery,
    val traj: Trajectories,
    val driver: GamepadEx,
    val slideAdjustSpeed: Double
) {
    var specimenToggle: Boolean = true

    val arm: Arm = robot.arm
    val grip: Grip = robot.grip

    fun pivotMove(pos: Double) = SequentialCommandGroup(
        InstantCommand({arm.movePivot(pos)}),
        WaitUntilCommand { arm.pivotIsFinished() }
    )

    fun pivotSet(state: PivotState) = SequentialCommandGroup(
        InstantCommand({arm.setPivot(state)}),
        WaitUntilCommand { arm.pivotIsFinished() }
    )

    fun slideSet(state: SlideState) = SequentialCommandGroup(
        InstantCommand({arm.setSlide(state)}),
        WaitUntilCommand { arm.slideIsFinished() }
    )

    fun slideMove(pos: Double) = SequentialCommandGroup(
        InstantCommand({arm.moveSlide(pos)}),
        WaitUntilCommand { arm.slideIsFinished() }
    )

    fun clawSet(state: ClawState) = SequentialCommandGroup(
        InstantCommand({grip.setClaw(state)}),
        WaitUntilCommand { grip.hasClawFinished() }
    )

    fun openClaw() = clawSet(ClawState.OPEN)
    fun closeClaw() = clawSet(ClawState.CLOSED)

    fun wristSet(state: WristState) = SequentialCommandGroup(
        InstantCommand({grip.setWrist(state)}),
        WaitUntilCommand { grip.hasWristFinished() }
    )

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
            pivotMove(35.0),
            wristDown(),
            openClaw()
        )
    )

    fun toggleSpecimen() = ConditionalCommand(
        depositSpecimen().andThen(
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

    fun goBasket(basket: HighLow) = SequentialCommandGroup(
        // move the pivot and slide to go to the high basket, depositing back
        pivotSet(PivotState.DEPOSITBACK).alongWith(
            ConditionalCommand(
                slideSet(SlideState.HIGHBASKET),
                slideSet(SlideState.LOWBASKET)
            ) { basket == HighLow.HIGH }
        ),
        wristDown()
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
        slideSet(SlideState.IN),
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

    fun prepPickup() = SequentialCommandGroup(
        wristDown().alongWith(openClaw()),
        slideSet(SlideState.SLIGHTLYOUT).raceWith(WaitCommand(500))
    )

    fun depositSpecimen() = SequentialCommandGroup(
        closeClaw(),
        pivotSet(PivotState.UP).alongWith(wristUp())
    )

    fun hookSpecimen() = SequentialCommandGroup(
        slideSet(SlideState.SLIGHTLYOUT),
        ScheduleCommand(pivotMove(87.0)),
        WaitCommand(500)
    )

    fun basket(basket: HighLow) = ParallelCommandGroup(
        goBasket(basket),
        FollowTrajectorySequence(traj.toBasket)
    )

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

    fun deliverSampleToBasket(basket: HighLow) = SequentialCommandGroup(
        basket(basket),
        openClaw(),
        wristDown(),
        ParallelCommandGroup(
            closeClaw(),
            pivotSet(PivotState.MIDDLE),
            slideSet(SlideState.SLIGHTLYOUT)
        ),
        WaitCommand(500)
    )

    fun cycleSample(sample: Int) = SequentialCommandGroup(
        FollowTrajectorySequence(traj.getSample(sample)),
        closeClaw(),
    )

    fun comeBack() = SequentialCommandGroup(
        InstantCommand({ robot.arm.setPivot(PivotState.DOWN) }),
        WaitUntilCommand { robot.arm.pivotPosition <= ArmTuning.pivotHorizontalPosition + 5.0 },
        openClaw().alongWith(WaitUntilCommand { robot.arm.pivotIsFinished() })
    )

    fun park() = SequentialCommandGroup(
        FollowTrajectorySequence(traj.park()),
        InstantCommand({ robot.arm.movePivot(ArmTuning.pivotUpPosition - 2.0) })
    )

}