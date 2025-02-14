package org.firstinspires.ftc.teamcode

import com.acmerobotics.roadrunner.trajectory.Trajectory
import com.arcrobotics.ftclib.command.CommandBase
import com.arcrobotics.ftclib.command.ConditionalCommand
import com.arcrobotics.ftclib.command.InstantCommand
import com.arcrobotics.ftclib.command.ParallelCommandGroup
import com.arcrobotics.ftclib.command.SequentialCommandGroup
import com.arcrobotics.ftclib.command.WaitCommand
import com.arcrobotics.ftclib.command.WaitUntilCommand
import com.arcrobotics.ftclib.gamepad.GamepadEx
import com.arcrobotics.ftclib.gamepad.GamepadKeys
import org.firstinspires.ftc.teamcode.cmds.closeClaw
import org.firstinspires.ftc.teamcode.cmds.openClaw
import org.firstinspires.ftc.teamcode.cmds.pivotMove
import org.firstinspires.ftc.teamcode.cmds.pivotSet
import org.firstinspires.ftc.teamcode.cmds.slideSet
import org.firstinspires.ftc.teamcode.cmds.wristDown
import org.firstinspires.ftc.teamcode.cmds.wristUp
import org.firstinspires.ftc.teamcode.states.ClawState
import org.firstinspires.ftc.teamcode.states.PivotState
import org.firstinspires.ftc.teamcode.states.SlideState
import org.firstinspires.ftc.teamcode.states.WristState
import org.firstinspires.ftc.teamcode.subsystems.Arm
import org.firstinspires.ftc.teamcode.trajectorysequence.TrajectorySequence

class Commands //        robot=Robot;
    ( //            Jeffery Robot,
    val driver: GamepadEx,
    val slideAdjustSpeed: Double
) {
    var specimenToggle: Boolean = true
    val robot: Jeffery = Jeffery.getInstance()
    val traj: Trajectories = Trajectories.instance

    fun slideAdjustCommand() = InstantCommand({
        val vector =
            driver.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER) - driver.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER)
        robot.arm.adjustSlide(vector * slideAdjustSpeed)
    })

    fun getSpecimen() = SequentialCommandGroup(
        InstantCommand({ specimenToggle = true }),
        ParallelCommandGroup(
            slideSet(SlideState.IN),
            pivotMove(37.0),
            wristDown(),
            closeClaw()
        )
    )

    fun toggleSpecimen() = ConditionalCommand(
        depositSpecimen().andThen(
            InstantCommand({ specimenToggle = false })
        ), hookSpecimen().andThen(getSpecimen())
    ) { specimenToggle }

    fun isBusy(): Boolean {
        return robot.arm.pivotIsFinished
                && robot.arm.slideIsFinished
                && robot.grip.hasClawFinished()
                && robot.grip.hasWristFinished()
    }

    fun initCommand() = ParallelCommandGroup(
        pivotSet(PivotState.DOWN),
        slideSet(SlideState.IN),
        wristDown(),
        closeClaw()
    )

    fun goHighBasket() = SequentialCommandGroup(
        InstantCommand({
            // move the pivot and slide to go to the high basket, depositing back
            robot.arm.setPivot(PivotState.DEPOSITBACK)
            robot.arm.setSlide(SlideState.HIGHBASKET)
        }), WaitUntilCommand { robot.arm.slideIsFinished },
        wristUp()
    )

    fun getDownFromBasketCommand() = SequentialCommandGroup(
        InstantCommand({
            robot.grip.setClaw(
                ClawState.OPEN
            )
        }),
        WaitUntilCommand { robot.grip.hasClawFinished() },
        InstantCommand({
            robot.grip.setWrist(
                WristState.DOWN
            )
        }),
        WaitUntilCommand { robot.grip.hasWristFinished() },
        InstantCommand({
            robot.grip.setClaw(ClawState.CLOSED)
            robot.arm.setPivot(PivotState.MIDDLE)
            robot.arm.setSlide(SlideState.IN)
        }),
        WaitUntilCommand { robot.arm.slideIsFinished },
        InstantCommand({
            robot.arm.setPivot(
                PivotState.HORIZONTAL
            )
        }),  //        new InstantCommand(() -> robot.arm.setPivot(PivotState.DOWN)),
        WaitUntilCommand { robot.arm.pivotIsFinished }
    )

    fun intakeCommand() = InstantCommand({
        robot.arm.setPivot(PivotState.HORIZONTAL)
        robot.arm.setSlide(SlideState.SUBMERSIBLE)
        robot.grip.setClaw(ClawState.CLOSED)
        robot.grip.setWrist(WristState.DOWN)
    })

    fun pickupCommand() = InstantCommand({
        robot.arm.setPivot(PivotState.DOWN)
        robot.arm.setSlide(SlideState.IN)
        robot.grip.setWrist(WristState.DOWN)
    })

    fun highChamberReadyPos() = InstantCommand({
        robot.arm.setPivot(
            PivotState.HIGHCHAMBER
        )
    })

    fun highChamberClipPos() = InstantCommand({ //robot.arm.movePivot(63.0);
        robot.arm.moveSlide(2.7)
    })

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
        WaitUntilCommand { robot.arm.slideIsFinished },
        InstantCommand({
            robot.arm.pivotSetpoint =
                Arm.pivotDownPosition + 2.0
        }),
        WaitUntilCommand { robot.arm.pivotPosition <= Arm.pivotHorizontalPosition }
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
        pivotMove(87.0).raceWith(WaitCommand(500))
    )

    fun highBasket() = ParallelCommandGroup(
        goHighBasket(),
        FollowTrajectorySequence(traj.toHighBasket)
    )

    class FollowTrajectorySequence(val trajectorySequence: TrajectorySequence) :
        CommandBase() {
        private val robot: Jeffery = Jeffery.getInstance()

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
        private val robot: Jeffery = Jeffery.getInstance()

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

    fun cycleSample(sample: Int) = SequentialCommandGroup(
        FollowTrajectorySequence(traj.getSample(sample)),
        closeClaw(),
        highBasket(),
        openClaw(),
        wristDown(),
        ParallelCommandGroup(
            closeClaw(),
            pivotSet(PivotState.MIDDLE),
            slideSet(SlideState.SLIGHTLYOUT)
        ),
        WaitCommand(500)
    )

    fun comeBack() = SequentialCommandGroup(
        InstantCommand({ robot.arm.setPivot(PivotState.DOWN) }),
        WaitUntilCommand { robot.arm.pivotPosition <= Arm.pivotHorizontalPosition + 5.0 },
        openClaw().alongWith(WaitUntilCommand { robot.arm.pivotIsFinished })
    )

    fun park() = SequentialCommandGroup(
        FollowTrajectorySequence(traj.park()),
        InstantCommand({ robot.arm.movePivot(Arm.pivotUpPosition - 2.0) })
    )

    init {
        instance = this
    }

    companion object {
        lateinit var instance: Commands
            private set
    }
}