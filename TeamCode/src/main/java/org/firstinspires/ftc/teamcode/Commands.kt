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
    fun init() {
        instance=this
    }
    var specimenToggle: Boolean = true
    val robot: Jeffery = Jeffery.getInstance()

    fun slideAdjustCommand() = InstantCommand({
        val vector =
            driver.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER) - driver.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER)
        robot.arm.adjustSlide(vector * slideAdjustSpeed)
    })

    //    public SequentialCommandGroup readyHangSpecimen = new SequentialCommandGroup(
    //            new InstantCommand(() -> {
    //                robot.arm.movePivot(79);
    //                robot.arm.moveSlide(14.1322);
    //                robot.grip.setWrist(WristState.DOWN);
    //                robot.grip.setClaw(ClawState.CLOSED);
    //            }),
    //            new WaitUntilCommand(() -> isBusy(robot))
    //    );
    //
    //    public SequentialCommandGroup hangSpecimen = new SequentialCommandGroup(
    //            new InstantCommand(() -> robot.arm.movePivot(100)),
    //            new WaitUntilCommand(() -> robot.arm.pivotIsFinished),
    //            new InstantCommand(() -> robot.grip.setClaw(ClawState.OPEN)),
    //            new WaitUntilCommand(() -> robot.grip.hasClawFinished())
    //    );

    fun getSpecimen() = SequentialCommandGroup(
        InstantCommand({ specimenToggle = true }),
        InstantCommand({
            robot.arm.setSlide(SlideState.IN)
            robot.arm.movePivot(32.0)
            robot.grip.setWrist(WristState.DOWN)
            robot.grip.setClaw(ClawState.OPEN)
        }),
        WaitUntilCommand { isBusy(robot) }
    )

    fun toggleSpecimen() = ConditionalCommand(
        depositSpecimen().andThen(
            InstantCommand({ specimenToggle = false })
        ), hookSpecimen().andThen(getSpecimen())
    ) { specimenToggle }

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
    fun isBusy(r: Jeffery): Boolean {
        return r.arm.pivotIsFinished
                && r.arm.slideIsFinished
                && r.grip.hasClawFinished()
                && r.grip.hasWristFinished()
    }

    fun initCommand() = InstantCommand({
        robot.arm.setPivot(PivotState.DOWN)
        robot.arm.setSlide(SlideState.IN)
        robot.grip.setWrist(WristState.DOWN)
        robot.grip.setClaw(ClawState.CLOSED)
    })

    fun goHighBasket() = SequentialCommandGroup(
        InstantCommand({
            // move the pivot and slide to go to the high basket, depositing back
            robot.arm.setPivot(PivotState.DEPOSITBACK)
            robot.arm.setSlide(SlideState.HIGHBASKET)
        }), WaitUntilCommand { robot.arm.slideIsFinished },
        InstantCommand({
            // move wrist to UP position when the slide has finished moving
            robot.grip.setWrist(WristState.UP)
        }),
        WaitUntilCommand { robot.grip.hasWristFinished() }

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
    }
    )

    fun waitOdo() = WaitUntilCommand { !robot.odometry.isBusy }

    //    public SequentialCommandGroup closeClaw = new SequentialCommandGroup(
    //            new InstantCommand(() -> robot.grip.setClaw(ClawState.CLOSED)),
    //            new WaitUntilCommand(() -> robot.grip.hasClawFinished())
    //    );
    fun getDown() = SequentialCommandGroup(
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
            robot.arm.pivotSetpoint =
                Arm.pivotDownPosition + 2.0
        }),
        WaitUntilCommand { robot.arm.pivotPosition <= Arm.pivotHorizontalPosition }
    )

    fun prepPickup() = SequentialCommandGroup(
        InstantCommand({
            robot.grip.setWrist(
                WristState.DOWN
            )
        }),
        ParallelCommandGroup(
            SequentialCommandGroup(
                InstantCommand({
                    robot.grip.setClaw(
                        ClawState.OPEN
                    )
                }),
                WaitUntilCommand { robot.grip.hasClawFinished() }
            ),
            SequentialCommandGroup(
                InstantCommand({ robot.arm.moveSlide(2.5) }),
                WaitCommand(500)
            )
        )
    )

    fun closeClaw() = SequentialCommandGroup(
        InstantCommand({
            robot.grip.setClaw(
                ClawState.CLOSED
            )
        }),
        WaitUntilCommand { robot.grip.hasClawFinished() }
    )

    fun openClaw() = SequentialCommandGroup(
        InstantCommand({
            robot.grip.setClaw(
                ClawState.OPEN
            )
        }),
        WaitUntilCommand { robot.grip.hasClawFinished() }
    )


    fun depositSpecimen() = SequentialCommandGroup(
        InstantCommand({
            robot.grip.setClaw(
                ClawState.CLOSED
            )
        }),
        WaitUntilCommand { robot.grip.hasClawFinished() },
        InstantCommand({
            robot.arm.setPivot(PivotState.UP)
            robot.grip.setWrist(WristState.UP)
        }),
        WaitUntilCommand { isBusy(robot) }
    )

    fun hookSpecimen() = SequentialCommandGroup(
        InstantCommand({ robot.arm.moveSlide(2.5) }),
        WaitUntilCommand { robot.arm.slideIsFinished },
        InstantCommand({ robot.arm.movePivot(87.0) }),
        WaitCommand(500)
    )

    companion object {
        lateinit var instance: Commands
            private set
    }
}