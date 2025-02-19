package org.firstinspires.ftc.teamcode

import com.acmerobotics.roadrunner.geometry.Pose2d
import com.acmerobotics.roadrunner.geometry.Vector2d
import org.firstinspires.ftc.teamcode.drive.DriveConstants
import org.firstinspires.ftc.teamcode.states.Side
import org.firstinspires.ftc.teamcode.subsystems.Odometry
import org.firstinspires.ftc.teamcode.trajectorysequence.TrajectorySequence
import org.firstinspires.ftc.teamcode.trajectorysequence.TrajectorySequenceBuilder
import org.firstinspires.ftc.teamcode.util.trajSeqBuilder
import org.firstinspires.ftc.teamcode.util.trajBuilder
import java.lang.Math.toRadians

class Trajectories(val robot: Jeffery, val side: Side?) {
    val initPose: Pose2d
    init {
        initPose = if (side == Side.LEFT) {
            Poses.leftStartPos
        } else if (side == Side.RIGHT) {
            Poses.rightStartPos
        } else {
            PoseStorage.pose
        }
        robot.odometry.poseEstimate = initPose
    }
    val forwardDir: Double = toRadians(270.0)

    fun pushPreload(): ((Pose2d) -> TrajectorySequence) = { x -> trajSeqBuilder(x)
            .setAccelConstraint(Odometry.getAccelerationConstraint(50.0))
            .strafeTo(Vector2d(56.0, initPose.y - 2))
            .resetAccelConstraint()
            .strafeRight(8.0)
            .build() }

    fun getSample(sample: Int): ((Pose2d) -> TrajectorySequence) = { x -> trajSeqBuilder(x)
            .strafeTo(Vector2d(
                Poses.firstSamplePos.x+(Poses.ss*(sample-1)),
                Poses.firstSamplePos.y
            )).build()
    }

    fun toBasket(): ((Pose2d) -> TrajectorySequence) = { x -> trajSeqBuilder(x) // goto high basket
            .lineToSplineHeading(Poses.backFacingBasket)
            .build()
    }

    // get another sample
    fun getNextSample(sample: Int): ((Pose2d) -> TrajectorySequence) = { x -> val space = Poses.ss*(sample-1); trajSeqBuilder(x)
            .lineToSplineHeading(
                Pose2d(
                    Poses.firstSamplePos.x+space,
                    Poses.backFacingBasket.y - 5,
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
            .lineToConstantHeading(Vector2d(
                Poses.firstSamplePos.x+space,
                Poses.firstSamplePos.y
            ))
            .resetConstraints()
            .build()
    }

    fun park(): ((Pose2d) -> TrajectorySequence) = { x -> trajSeqBuilder(x)
            //.setAccelConstraint(Odometry.getAccelerationConstraint(22.0))
            //.setVelConstraint(Odometry.getVelocityConstraint(50.0, DriveConstants.MAX_ANG_VEL, DriveConstants.TRACK_WIDTH))
            .lineToSplineHeading(Poses.infrontOfParkPose)
            //.resetConstraints()
            .lineToSplineHeading(Poses.ascentParkPos)
            .build()
    }

    fun cycleSpecimen(specimen: Int): ((Pose2d) -> TrajectorySequence) = { x -> trajSeqBuilder(x)
        .setVelConstraint(
            Odometry.getVelocityConstraint(
                30.0,
                DriveConstants.MAX_ANG_VEL,
                DriveConstants.TRACK_WIDTH
            )
        )
        .lineToConstantHeading(Vector2d(
            Poses.getSpecimenPos.x+20,
            Poses.getSpecimenPos.y-5
        ))
        .splineToConstantHeading(Vector2d(
            Poses.chamberPos.x + (specimen*Poses.specimenSpacing),
            Poses.chamberPos.y
        ), toRadians(270.0))
        .build()
    }

    fun driveToChamber(specimen: Int): ((Pose2d) -> TrajectorySequence) = { x -> trajSeqBuilder(x)
        .lineToSplineHeading(Pose2d(
            Poses.chamberPos.x + (specimen*Poses.specimenSpacing),
            Poses.chamberPos.y,
            Poses.chamberPos.heading
        ))
        .build()
    }

    fun driveToGetSpecimen(): ((Pose2d) -> TrajectorySequence) = { x -> trajSeqBuilder(x)
        .lineToConstantHeading(Vector2d(Poses.getSpecimenPos.x,Poses.getSpecimenPos.y-12))
        .setVelConstraint(
            Odometry.getVelocityConstraint(
                30.0,
                DriveConstants.MAX_ANG_VEL,
                DriveConstants.TRACK_WIDTH
            )
        )
        .lineToConstantHeading(Poses.getSpecimenPos.vec())
        .resetConstraints()
        .build()
    }

    fun parkRight(): ((Pose2d) -> TrajectorySequence) = { x ->
        trajSeqBuilder(x)
            .lineToSplineHeading(Pose2d(Poses.getSpecimenPos.x, Poses.rightStartPos.y, toRadians(270.0)))
            .build()
    }

    fun pushRightSpikes(): ((Pose2d) -> TrajectorySequence) = { x -> trajSeqBuilder(x)
//        .forward(5.0)
            .setVelConstraint(
                Odometry.getVelocityConstraint(
                    30.0, 
                    DriveConstants.MAX_ANG_VEL,
                    DriveConstants.TRACK_WIDTH
                )
            )
            .splineToConstantHeading(Vector2d(-22.0,45.0),toRadians(180.0))
            .splineToConstantHeading(Vector2d(-35.0,34.0),toRadians(-90.0))
            .lineToConstantHeading(Vector2d(-35.0,22.0))
            .splineToConstantHeading(Vector2d(Poses.fSampleX,12.0),toRadians(90.0))
            .waitSeconds(0.0)
            .lineToConstantHeading(Vector2d(Poses.fSampleX,Poses.dPush))
            .lineToConstantHeading(Vector2d(Poses.fSampleX,12.0))
            .waitSeconds(0.0)
            .splineToConstantHeading(Vector2d(Poses.fSampleX-Poses.ss,12.0),toRadians(-270.0))
            .lineToConstantHeading(Vector2d(Poses.fSampleX-Poses.ss,Poses.dPush))
            .lineToConstantHeading(Vector2d(Poses.fSampleX-Poses.ss,12.0))
            .waitSeconds(0.0)
            .splineToConstantHeading(Vector2d(Poses.fSampleX-Poses.ss*2,12.0),toRadians(-270.0))
            .lineToConstantHeading(Vector2d(Poses.fSampleX-Poses.ss*2,Poses.dPush))
            .resetConstraints()
            .build()
    }
}
