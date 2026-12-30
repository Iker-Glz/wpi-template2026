// Copyright (c) 2025-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems.superstructure;

import edu.wpi.first.math.filter.LinearFilter;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.math.interpolation.InterpolatingTreeMap;
import edu.wpi.first.math.interpolation.InverseInterpolator;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.subsystems.drive.Drive;
import lombok.experimental.ExtensionMethod;
import org.littletonrobotics.frc2026.FieldConstants;
import org.littletonrobotics.frc2026.Mock.Logger;
import org.littletonrobotics.frc2026.Mock.RobotState;
import org.littletonrobotics.frc2026.launcher.LaunchCalculator;
import org.littletonrobotics.frc2026.util.geometry.AllianceFlipUtil;
import org.littletonrobotics.frc2026.util.geometry.GeomUtil;


@ExtensionMethod({GeomUtil.class})
public class ShootCalculator {
    private static ShootCalculator instance;

    private final LinearFilter turretAngleFilter =
        LinearFilter.movingAverage((int) (0.1 / SuperstructureConstants.kLoopPeriodSecs));

    private Rotation2d lastTurretAngle;
    private Rotation2d turretAngle;
    private double turretVelocity;

    StructPublisher<Pose2d> lookaheadPosePublisher = NetworkTableInstance.getDefault()
			.getStructTopic("shootCalculator/LookaheadPose", Pose2d.struct)
			.publish();

    public static ShootCalculator getInstance() {
        if (instance == null) instance = new ShootCalculator();
        return instance;
    }

    public record ShootingParameters(
        boolean isValid,
        Rotation2d turretAngle,
        double turretVelocity,
        Translation2d target) {}

    // Cache parameters
    private ShootingParameters latestParameters = null;

    private static double phaseDelay = LaunchCalculator.getInstance().phaseDelay;
    private static final InterpolatingDoubleTreeMap timeOfFlightMap = LaunchCalculator.getInstance().timeOfFlightMap;


    public ShootingParameters getParameters() {
        // if (latestParameters != null) {
        //   return latestParameters;
        // }
        var launchParams = LaunchCalculator.getInstance().getParameters();
        double minDistance = launchParams.passing()
                ? LaunchCalculator.passingMinDistance : LaunchCalculator.minDistance;
        double maxDistance = launchParams.passing()
                ? LaunchCalculator.passingMaxDistance : LaunchCalculator.maxDistance;

        // Calculate estimated pose while accounting for phase delay
        Pose2d estimatedPose = RobotState.getInstance().getEstimatedPose();
        ChassisSpeeds robotRelativeVelocity = RobotState.getInstance().getRobotVelocity();
        estimatedPose =
            estimatedPose.exp(
                new Twist2d(
                    robotRelativeVelocity.vxMetersPerSecond * phaseDelay,
                    robotRelativeVelocity.vyMetersPerSecond * phaseDelay,
                    robotRelativeVelocity.omegaRadiansPerSecond * phaseDelay));

        // Calculate distance from turret to target
        Translation2d target = launchParams.target();
        Pose2d turretPosition = estimatedPose.transformBy(SuperstructureConstants.kRobotToTurret.toTransform2d());
        double turretToTargetDistance = target.getDistance(turretPosition.getTranslation());

        // Calculate field relative turret velocity
        ChassisSpeeds robotVelocity = RobotState.getInstance().getFieldVelocity();
        double robotAngle = estimatedPose.getRotation().getRadians();
        double turretVelocityX =
            robotVelocity.vxMetersPerSecond
                + robotVelocity.omegaRadiansPerSecond
                    * (-SuperstructureConstants.kRobotToTurret.getY() * Math.cos(robotAngle)
                        - SuperstructureConstants.kRobotToTurret.getX() * Math.sin(robotAngle));
        double turretVelocityY =
            robotVelocity.vyMetersPerSecond
                + robotVelocity.omegaRadiansPerSecond
                    * (SuperstructureConstants.kRobotToTurret.getX() * Math.cos(robotAngle)
                        - SuperstructureConstants.kRobotToTurret.getY() * Math.sin(robotAngle));

        // el for es para mas acurracy en shoot on the move xd
        double timeOfFlight;
        Pose2d lookaheadPose = turretPosition;
        double lookaheadTurretToTargetDistance = turretToTargetDistance;
        for (int i = 0; i < 20; i++) {
        timeOfFlight = timeOfFlightMap.get(lookaheadTurretToTargetDistance);
        double offsetX = turretVelocityX * timeOfFlight;
        double offsetY = turretVelocityY * timeOfFlight;
        lookaheadPose =
            new Pose2d(
                turretPosition.getTranslation().plus(new Translation2d(offsetX, offsetY)),
                turretPosition.getRotation());
        lookaheadTurretToTargetDistance = target.getDistance(lookaheadPose.getTranslation());
        }

        // Calculate parameters accounted for imparted velocity
        turretAngle = target.minus(lookaheadPose.getTranslation()).getAngle();
        if (lastTurretAngle == null) lastTurretAngle = turretAngle;
        turretVelocity =
            turretAngleFilter.calculate(
                turretAngle.minus(lastTurretAngle).getRadians() / SuperstructureConstants.kLoopPeriodSecs);
        lastTurretAngle = turretAngle;
        Logger.recordOutput("ShootDebug/TurretAngleDeg", turretAngle.getDegrees());
        Logger.recordOutput("ShootDebug/OmegaRadPerSec", robotVelocity.omegaRadiansPerSecond);
        Logger.recordOutput("ShootDebug/TurretVelocityX", turretVelocityX);
        Logger.recordOutput("ShootDebug/TurretVelocityY", turretVelocityY);
        Logger.recordOutput("ShootDebug/ActualHeadingDeg", Drive.mInstance.getHeading().getDegrees());
        latestParameters =
            new ShootingParameters(
                lookaheadTurretToTargetDistance >= minDistance
                    && lookaheadTurretToTargetDistance <= maxDistance,
                turretAngle,
                turretVelocity,
                target);

        // Log calculated values
        lookaheadPosePublisher.set(lookaheadPose);
        SmartDashboard.putNumber("shootCalculator/TurretToTargetDistance", lookaheadTurretToTargetDistance);

        return latestParameters;
    }

    public void clearShootingParameters() {
        latestParameters = null;
    }
}