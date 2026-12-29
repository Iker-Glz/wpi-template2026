package org.littletonrobotics.frc2026.launcher;

import lombok.Getter;
import lombok.experimental.ExtensionMethod;

import static org.littletonrobotics.frc2026.launcher.LauncherConstants.robotToLauncher;
import org.littletonrobotics.frc2026.FieldConstants;
import org.littletonrobotics.frc2026.Mock.LoggedTunableNumber;
import org.littletonrobotics.frc2026.Mock.Logger;
import org.littletonrobotics.frc2026.Mock.RobotState;
import org.littletonrobotics.frc2026.util.geometry.AllianceFlipUtil;
import org.littletonrobotics.frc2026.util.geometry.Bounds;
import org.littletonrobotics.frc2026.util.geometry.GeomUtil;

import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.Seconds;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.LinearFilter;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.math.interpolation.InterpolatingTreeMap;
import edu.wpi.first.math.interpolation.InverseInterpolator;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.lib.util.LimelightHelpers.PoseEstimate;
import frc.robot.RobotConstants;

import java.util.List;
import java.util.logging.Handler;
import java.util.zip.ZipEntry;

@ExtensionMethod({GeomUtil.class})
public class LaunchCalculator {
    private static LaunchCalculator instance;

    private static final double loopPeriodSecs = 0.02;

    @Getter private double hoodOffsetManual = 0.0;
    @Getter private static double hoodTuneableValue = 20;
    @Getter private static double flywheelTuneableValue = 180.0;

    // para shoot on the move    
    private final LinearFilter hoodAngleFilter =
            LinearFilter.movingAverage((int) (0.4 / loopPeriodSecs));
    private final LinearFilter driveAngleFilter =
            LinearFilter.movingAverage((int) (1.5 / loopPeriodSecs));

    private double lastHoodAngle = Double.NaN;
    private Rotation2d lastDriveAngle = null;

    public record LaunchingParameters(
            boolean isValid,
            Rotation2d driveAngle,
            AngularVelocity driveVelocity,
            Angle hoodAngle,
            AngularVelocity hoodVelocity,
            AngularVelocity flywheelSpeed,
            AngularVelocity flywheelSpeedSave,
            Distance distance,
            Distance distanceNoLookahead,
            Time timeOfFlight,
            boolean passing,
            Translation2d target,
            boolean passingTrench) {}

    public record LaunchPreset(
            LoggedTunableNumber hoodAngleDeg,
            LoggedTunableNumber flywheelSpeed) {}

    public record LaunchParameters(
            double hoodAngleDeg,
            double flywheelSpeedRadS,
            double distanceMeters) {}

    public static final double hubPresetDistance     = 0.96;
    public static final double towerPresetDistance   = 2.5;
    public static final double trenchPresetDistance  = 3.03;
    public static final double outpostPresetDistance = 4.84;

    public static final LoggedTunableNumber hoodInterpolation;
    public static final LoggedTunableNumber flywheelInterpolation;

    public static final double minDistance;
    public static final double maxDistance;
    public static final double passingMinDistance;
    public static final double passingMaxDistance;
    public static final double phaseDelay;
    public static final double flywheelOffset;
    public static final double hoodOffset;

    private static final Translation2d kGoalPosition =
            new Translation2d(4.623220920562744, 4.031761169433594);
    private static final Translation2d kLeftPassPosition =
            new Translation2d(0.635, 1.4224); 
    private static final Translation2d kRightPassPosition =
            new Translation2d(0.635, 6.5776); 

    private static final double hubPassLine =
            FieldConstants.LinesHorizontal.rightBumpStart - Inches.of(10.875).in(Meters);

    private static final Bounds towerBound =
            new Bounds(0, Units.inchesToMeters(46),
                    Units.inchesToMeters(129), Units.inchesToMeters(168));
    private static final Bounds nearHubBound =
            new Bounds(
                    FieldConstants.LinesVertical.neutralZoneNear,
                    FieldConstants.LinesVertical.neutralZoneNear + Units.inchesToMeters(65),
                    FieldConstants.LinesHorizontal.rightBumpStart,
                    FieldConstants.LinesHorizontal.leftBumpEnd);
    private static final Bounds farHubBound =
            new Bounds(
                    FieldConstants.LinesVertical.oppAllianceZone,
                    FieldConstants.fieldLength,
                    FieldConstants.LinesHorizontal.rightBumpStart,
                    FieldConstants.LinesHorizontal.leftBumpEnd);


    private static final InterpolatingTreeMap<Double, Rotation2d> hoodAngleMap =
            new InterpolatingTreeMap<>(InverseInterpolator.forDouble(), Rotation2d::interpolate);
    private static final InterpolatingDoubleTreeMap flywheelSpeedMap =
            new InterpolatingDoubleTreeMap();
    public static final InterpolatingDoubleTreeMap timeOfFlightMap =
            new InterpolatingDoubleTreeMap();

    private static final InterpolatingTreeMap<Double, Rotation2d> passingHoodAngleMap =
            new InterpolatingTreeMap<>(InverseInterpolator.forDouble(), Rotation2d::interpolate);
    private static final InterpolatingDoubleTreeMap passingFlywheelSpeedMap =
            new InterpolatingDoubleTreeMap();
    private static final InterpolatingDoubleTreeMap passingTimeOfFlightMap =
            new InterpolatingDoubleTreeMap();

    private static final List<Double> mapDistances = List.of(
            1.43, 1.9, 2.5, 3.0, 3.49, 4.0);


    public static final double[] distancesTested = {1.43, 1.9, 2.5, 3.0, 3.49, 4.0, 4.53};
    public static final double[] shootingDistancesTested = {1.21, 1.68, 2.28, 2.78, 3.27, 3.78, 4.31};
    public static final double[] passingDistancesTested = {5.0, 7.0, 9.0, 10.0};

    static {
        minDistance      = 0.9;
        maxDistance      = 5.0;
        passingMinDistance = 0.0;
        passingMaxDistance = 12.0;
        phaseDelay       = 0.03;
        flywheelOffset = 0;
        hoodOffset = 0;

        hoodAngleMap.put(shootingDistancesTested[0], Rotation2d.fromDegrees(2.0));
        hoodAngleMap.put(shootingDistancesTested[1], Rotation2d.fromDegrees(10));
        hoodAngleMap.put(shootingDistancesTested[2], Rotation2d.fromDegrees(15.5));
        hoodAngleMap.put(shootingDistancesTested[3], Rotation2d.fromDegrees(20));
        hoodAngleMap.put(shootingDistancesTested[4], Rotation2d.fromDegrees(21));//25
        hoodAngleMap.put(shootingDistancesTested[5], Rotation2d.fromDegrees(25));//30
        hoodAngleMap.put(shootingDistancesTested[6], Rotation2d.fromDegrees(27.5));

        flywheelSpeedMap.put(shootingDistancesTested[0], 170.0);
        flywheelSpeedMap.put(shootingDistancesTested[1], 172.0);
        flywheelSpeedMap.put(shootingDistancesTested[2], 175.0);
        flywheelSpeedMap.put(shootingDistancesTested[3], 180.0);
        flywheelSpeedMap.put(shootingDistancesTested[4], 200.0);
        flywheelSpeedMap.put(shootingDistancesTested[5], 210.0);
        flywheelSpeedMap.put(shootingDistancesTested[6], 225.0);

        timeOfFlightMap.put(shootingDistancesTested[0], 1.06);
        timeOfFlightMap.put(shootingDistancesTested[1], 1.09);
        timeOfFlightMap.put(shootingDistancesTested[2], 1.10);
        timeOfFlightMap.put(shootingDistancesTested[3], 1.18);
        timeOfFlightMap.put(shootingDistancesTested[4], 1.28);
        timeOfFlightMap.put(shootingDistancesTested[5], 1.35);
        timeOfFlightMap.put(shootingDistancesTested[6], 1.37);

        passingHoodAngleMap.put(passingDistancesTested[0], Rotation2d.fromDegrees(32.0));
        passingHoodAngleMap.put(passingDistancesTested[1], Rotation2d.fromDegrees(32.0));
        passingHoodAngleMap.put(passingDistancesTested[2], Rotation2d.fromDegrees(32.0));
        passingHoodAngleMap.put(passingDistancesTested[3], Rotation2d.fromDegrees(32.0));

        passingFlywheelSpeedMap.put(passingDistancesTested[0], 180.0);
        passingFlywheelSpeedMap.put(passingDistancesTested[1], 190.0);
        passingFlywheelSpeedMap.put(passingDistancesTested[2], 220.0);
        passingFlywheelSpeedMap.put(passingDistancesTested[3], 250.0);

        passingTimeOfFlightMap.put(passingMinDistance, 0.0);
        passingTimeOfFlightMap.put(passingMaxDistance, 0.0);

        hoodInterpolation = new LoggedTunableNumber(
                "LaunchCalculator/HoodInterpolation", hoodTuneableValue);
        flywheelInterpolation = new LoggedTunableNumber(
                "LaunchCalculator/FlywheelInterpolation", flywheelTuneableValue);
    }

    private LaunchCalculator() {
        var nt = edu.wpi.first.networktables.NetworkTableInstance.getDefault()
                .getTable("SmartDashboard");
        nt.getEntry("LaunchCalculator/HoodOffset").setDouble(0.0);
        nt.getEntry("LaunchCalculator/flywheelSpeedMultiplier").setDouble(100.0);
    }

    public static LaunchCalculator getInstance() {
        if (instance == null) instance = new LaunchCalculator();
        return instance;
    }

    public LaunchParameters interpolation() {
        hoodTuneableValue = hoodInterpolation.get();
        flywheelTuneableValue = flywheelInterpolation.get();

        Pose2d robotPose = RobotState.getInstance().getEstimatedPose();
        Translation2d goal = AllianceFlipUtil.apply(kGoalPosition);

        double distance = Math.hypot(
                robotPose.getX() - goal.getX(),
                robotPose.getY() - goal.getY());


        Logger.recordOutput("LaunchCalculator/DistanceToGoal", distance);
        Logger.recordOutput("LaunchCalculator/HoodAngleDeg", hoodTuneableValue);
        Logger.recordOutput("LaunchCalculator/HoodOffset", hoodOffsetManual);
        Logger.recordOutput("LaunchCalculator/FlywheelRadS", flywheelTuneableValue);
        SmartDashboard.putNumber("LaunchCalculator/DistanceToGoal", distance);
        
        return new LaunchParameters(hoodTuneableValue, flywheelTuneableValue, distance);
    }

    private LaunchingParameters latestParameters = null;
    private double latestParametersTimestamp = Double.NaN;

    public LaunchingParameters getParameters() {
        // commentar cache si no sirve son estas 4 lineas
        double now = Timer.getFPGATimestamp();
        if (latestParameters != null && (now - latestParametersTimestamp) < (loopPeriodSecs / 2.0)) {
            return latestParameters;
        }
        latestParametersTimestamp = now;

        // mas acurracy en la pos del robot
        Pose2d estimatedPose = RobotState.getInstance().getEstimatedPose();
        ChassisSpeeds robotRelativeVelocity = RobotState.getInstance().getRobotVelocity();
        estimatedPose = estimatedPose.exp(new Twist2d(
                robotRelativeVelocity.vxMetersPerSecond * phaseDelay,
                robotRelativeVelocity.vyMetersPerSecond * phaseDelay,
                robotRelativeVelocity.omegaRadiansPerSecond * phaseDelay));
        boolean passing =
        RobotConstants.isRedAlliance()?estimatedPose.getX()
                < AllianceFlipUtil.applyX(FieldConstants.LinesVertical.hubCenter):estimatedPose.getX()
                > FieldConstants.LinesVertical.hubCenter;

        
        // cambia el goal si esta pasando bolas o shooteando
        Translation2d target = RobotConstants.isRedAlliance()? 
        passing ? getPassingTarget() : AllianceFlipUtil.apply(kGoalPosition) :
        AllianceFlipUtil.apply(passing ? getPassingTarget() : kGoalPosition);
        
        String stringTarget = passing?"Passed":"Hub";
        SmartDashboard.putString("LaunchCalculator/targetString", stringTarget);
        Pose2d launcherPosition = estimatedPose.transformBy(robotToLauncher.toTransform2d());
        double launcherToTargetDistance = target.getDistance(launcherPosition.getTranslation());
        
        double launcherVelocityX = RobotState.getInstance().getFieldVelocity().vxMetersPerSecond;
        double launcherVelocityY = RobotState.getInstance().getFieldVelocity().vyMetersPerSecond;
        
        // time of flight si preguntan para que es el for es para mas especifico osea medir el time of flight varias veces
        double timeOfFlight = 0.0;
        Pose2d lookaheadPose = launcherPosition;
        double lookaheadLauncherToTargetDistance = launcherToTargetDistance;

        for (int i = 0; i < 20; i++) {
            timeOfFlight = passing
                    ? passingTimeOfFlightMap.get(lookaheadLauncherToTargetDistance)
                    : timeOfFlightMap.get(lookaheadLauncherToTargetDistance);
            lookaheadPose = new Pose2d(
                    launcherPosition.getTranslation().plus(new Translation2d(
                            launcherVelocityX * timeOfFlight,
                            launcherVelocityY * timeOfFlight)),
                    launcherPosition.getRotation());
            lookaheadLauncherToTargetDistance = target.getDistance(lookaheadPose.getTranslation());
        }

        Pose2d lookaheadRobotPose =
                lookaheadPose.transformBy(robotToLauncher.toTransform2d().inverse());
        Rotation2d driveAngle = getDriveAngleWithLauncherOffset(lookaheadRobotPose, target);
        Logger.recordOutput("LaunchCalculator/LookaheadRobotPose", lookaheadRobotPose);

        Logger.recordOutput(
        "LaunchCalculator/ShotTrajectory",
        new Pose2d[] { estimatedPose, lookaheadRobotPose, new Pose2d(target, Rotation2d.kZero) }
        );

        SmartDashboard.putNumber("LaunchCalculator/distanceToTarget", lookaheadLauncherToTargetDistance);
        

        double hoodAngle = passing
                ? passingHoodAngleMap.get(lookaheadLauncherToTargetDistance).getRadians()
                : hoodAngleMap.get(lookaheadLauncherToTargetDistance).getRadians();

        double flywheelSpeed = passing
                ? passingFlywheelSpeedMap.get(lookaheadLauncherToTargetDistance)
                : flywheelSpeedMap.get(lookaheadLauncherToTargetDistance);

        // que no se muera al inicio le da un heading para que no muera
        if (lastDriveAngle == null) lastDriveAngle = driveAngle;
        if (Double.isNaN(lastHoodAngle)) lastHoodAngle = hoodAngle;

        // velocidad para ajustar hood y drive angle para shoot on the move
        double hoodVelocity = hoodAngleFilter.calculate(
                (hoodAngle - lastHoodAngle) / loopPeriodSecs);
        lastHoodAngle = hoodAngle;

        double driveVelocity = driveAngleFilter.calculate(
                driveAngle.minus(lastDriveAngle).getRadians() / loopPeriodSecs);
        lastDriveAngle = driveAngle;

        var flippedPose = AllianceFlipUtil.apply(estimatedPose);
        boolean outsideOfBadBoxes = !(
                towerBound.contains(flippedPose.getTranslation())
                        || nearHubBound.contains(flippedPose.getTranslation())
                        || farHubBound.contains(flippedPose.getTranslation()));

        Pose2d pos = RobotConstants.isRedAlliance()?AllianceFlipUtil.apply(estimatedPose):estimatedPose;//y  7<y<1  4<x<5.2
        double x = pos.getX();
        double y = pos.getY();
        boolean xInTrench = (3.9<x&&x<5.1)||(10.9<x&&x<12.7);
        boolean yInTrench = 6.6<y||y<1.4; 
        boolean inTrench = xInTrench&&yInTrench;
        SmartDashboard.putBoolean("LaunchCalculator/inTrench", inTrench);

        latestParameters = new LaunchingParameters(
                outsideOfBadBoxes
                        && lookaheadLauncherToTargetDistance >= (passing ? passingMinDistance : minDistance)
                        && lookaheadLauncherToTargetDistance <= (passing ? passingMaxDistance : maxDistance),
                driveAngle,
                RadiansPerSecond.of(driveVelocity),
                Radians.of(hoodAngle + Units.degreesToRadians(hoodOffsetManual)),
                RadiansPerSecond.of(hoodVelocity),
                RadiansPerSecond.of(flywheelSpeed),
                RadiansPerSecond.of(flywheelSpeed*0.30),
                Meters.of(lookaheadLauncherToTargetDistance),
                Meters.of(launcherToTargetDistance),
                Seconds.of(timeOfFlight),
                passing,
                target,
                inTrench);

        Logger.recordOutput("LaunchCalculator/TargetPose",
                new Pose2d(target, Rotation2d.kZero));
        Logger.recordOutput("LaunchCalculator/LookaheadPose", lookaheadPose);
        Logger.recordOutput("LaunchCalculator/LookaheadDistance",
                lookaheadLauncherToTargetDistance);

        return latestParameters;
    }

    private static Rotation2d getDriveAngleWithLauncherOffset(
            Pose2d robotPose, Translation2d target) {
        Rotation2d fieldToHubAngle = target.minus(robotPose.getTranslation()).getAngle();
        Rotation2d hubAngle = new Rotation2d(Math.asin(MathUtil.clamp(
                robotToLauncher.getTranslation().getY()
                        / target.getDistance(robotPose.getTranslation()),
                -1.0, 1.0)));
        return fieldToHubAngle.plus(hubAngle).plus(robotToLauncher.getRotation().toRotation2d());
    }

    // para autos xd
    public static Pose2d getStationaryAimedPose(Translation2d robotTranslation, boolean forceBlue) {
        Translation2d target = FieldConstants.Hub.topCenterPoint.toTranslation2d();
        if (!forceBlue) target = AllianceFlipUtil.apply(target);
        return new Pose2d(robotTranslation,
                getDriveAngleWithLauncherOffset(robotTranslation.toPose2d(), target));
    }

    // para autos otravez xd
    public static double getNearestMapDistance(double currentDistance) {
        double nearest = mapDistances.get(0);
        double nearestDelta = Math.abs(currentDistance - nearest);
        for (double d : mapDistances) {
            double delta = Math.abs(currentDistance - d);
            if (delta < nearestDelta) {
                nearest = d;
                nearestDelta = delta;
            }
        }
        return nearest;
    }

    // para autos otravez xd
    public Pose2d getPoseAtNearestMapDistance() {
        Pose2d estimatedPose = RobotState.getInstance().getEstimatedPose();
        Translation2d target = AllianceFlipUtil.apply(kGoalPosition);
        double currentDistance = target.getDistance(estimatedPose.getTranslation());
        double desiredDistance = getNearestMapDistance(currentDistance);

        Translation2d robotToTarget = target.minus(estimatedPose.getTranslation());
        Translation2d targetToRobot = robotToTarget.times(-1.0 / currentDistance * desiredDistance);
        Translation2d goalTranslation = target.plus(targetToRobot);

        return getStationaryAimedPose(goalTranslation, false);
    }

    public static double getMinTimeOfFlight() {
        return timeOfFlightMap.get(minDistance);
    }

    public static double getMaxTimeOfFlight() {
        return timeOfFlightMap.get(maxDistance);
    }

    public double getNaiveTOF(double distance) {
        return timeOfFlightMap.get(distance);
    }

    public void clearLaunchingParameters() {
        latestParameters = null;
    }

    public void incrementHoodAngleOffset(double incrementDegrees) {
        hoodOffsetManual += incrementDegrees;
        SmartDashboard.putNumber("LaunchCalculator/HoodOffset", hoodOffsetManual);
    }

    public Translation2d getPassingTarget() {
        double flippedY = AllianceFlipUtil.apply(
                RobotState.getInstance().getEstimatedPose()).getY();
        boolean mirror = flippedY > FieldConstants.LinesHorizontal.center;
        return AllianceFlipUtil.apply(mirror ? kRightPassPosition : kLeftPassPosition);

        // if (FieldConstants.fieldWidth - hubPassLine > flippedY && flippedY > hubPassLine) {
        //     double interpolateZoneAmount =
        //             ((mirror ? FieldConstants.fieldWidth - flippedY : flippedY) - hubPassLine)
        //                     / (FieldConstants.LinesHorizontal.center - hubPassLine);
        //     double unflippedPoseY = mirror
        //             ? FieldConstants.fieldWidth - MathUtil.interpolate(
        //             yPassTarget, passingMinDistance, interpolateZoneAmount)
        //             : MathUtil.interpolate(yPassTarget, passingMinDistance, interpolateZoneAmount);
        //     return AllianceFlipUtil.apply(new Translation2d(xPassTarget, unflippedPoseY));
        // }

        // return AllianceFlipUtil.apply(new Translation2d(
        //         xPassTarget,
        //         mirror ? FieldConstants.fieldWidth - yPassTarget : yPassTarget));
    }
}