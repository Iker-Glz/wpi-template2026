package frc.robot.commands;

import java.util.Set;

import org.littletonrobotics.frc2026.FieldConstants;
import org.littletonrobotics.frc2026.util.geometry.AllianceFlipUtil;

import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

import static edu.wpi.first.units.Units.Centimeters;
import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Radians;

import frc.robot.trajectories.FollowYLineSwerveRequestCommand;
import frc.robot.trajectories.FollowXLineSwerveRequestCommand;
import frc.robot.trajectories.PIDToPoseCommand;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.wpilibj2.command.Command;  
import edu.wpi.first.wpilibj2.command.DeferredCommand;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.Robot;
import frc.robot.RobotConstants;
import frc.robot.autos.Utils.AutoHelpers;
import frc.robot.subsystems.drive.Drive;

public class AutoPassCommand {

    private static final Translation2d[] TRENCH_CENTERS = {
            FieldConstants.RightTrench,
            FieldConstants.LeftTrench,
            AllianceFlipUtil.forceApply(FieldConstants.LeftTrench),
            AllianceFlipUtil.forceApply(FieldConstants.RightTrench)
    };

    private static Translation2d[] BUMP_CENTERS = {
            new Translation2d(FieldConstants.RightTrench.getX(), 5.536086559295654),
            new Translation2d(FieldConstants.LeftTrench.getX(), 2.513244390487671),
            new Translation2d(),
            new Translation2d()

    };
    static {
        BUMP_CENTERS[2] = AllianceFlipUtil.forceApply(BUMP_CENTERS[0]);
        BUMP_CENTERS[3] = AllianceFlipUtil.forceApply(BUMP_CENTERS[1]);
    }

    public static Command autoPass(boolean forceAllianceFlip, boolean bump){
        return autoPass(forceAllianceFlip, bump, bump? 1.5 : 1.0);
    }

    public static Command autoPass(boolean forceAllianceFlip, boolean bump, double time) {
    return new DeferredCommand(
        () -> {
            Pose2d pose = Drive.mInstance.getPose();

            // boolean targetBumpTrench = bump;//para ver que si sirva en simulador
            // boolean targetBump = Robot.isReal()&&bump;
            boolean targetBump = bump;

            boolean allianceFlip = RobotConstants.isRedAlliance()?!forceAllianceFlip:forceAllianceFlip;   

            // que bumpers usar
            Translation2d[] centersToUse = targetBump?// true usar bump else trench
                allianceFlip?//el allianceflip usar o no usar
                    new Translation2d[]{
                        BUMP_CENTERS[2],
                        BUMP_CENTERS[3]
                    }:
                    new Translation2d[]{
                        BUMP_CENTERS[0],
                        BUMP_CENTERS[1]
                    }:
                allianceFlip?//lo mismo de force alliance flip
                    new Translation2d[]{
                        TRENCH_CENTERS[2],
                        TRENCH_CENTERS[3]
                    }:
                    new Translation2d[]{
                        TRENCH_CENTERS[0],
                        TRENCH_CENTERS[1]
                    };

            for (int i = 0; i < centersToUse.length; i++) {
                System.out.println(
                    "PASS candidate " + i +
                    " X=" + centersToUse[i].getX() +
                    " Y=" + centersToUse[i].getY() +
                    " distance=" +
                    pose.getTranslation().getDistance(centersToUse[i])
                );
            }

            // elejir bump o trench mas cercano
            Translation2d closestCenter = centersToUse[0];
            double minDistance = pose.getTranslation().getDistance(closestCenter);
            for (int i = 1; i < centersToUse.length; i++) {
                double distance = pose.getTranslation().getDistance(centersToUse[i]);
                if (distance < minDistance) {
                    minDistance = distance;
                    closestCenter = centersToUse[i];
                }
            }

            double targetY = closestCenter.getY();
            double x_c = closestCenter.getX();
            double gateStartX = x_c - 1.2;
            double gateEndX = x_c + 1.2;

            // era para checar lo del espejeo
            // Translation2d rawPose = pose.getTranslation();
            // Translation2d flippedPose = AllianceFlipUtil.apply(rawPose);

            // System.out.println("PASS/Raw Pose X: " + rawPose.getX());
            // System.out.println("PASS/Raw Pose Y: " + rawPose.getY());
            // System.out.println("PASS/Flipped Pose X: " + flippedPose.getX());
            // System.out.println("PASS/Flipped Pose Y: " + flippedPose.getY());
            // System.out.println("PASS/Robot X: " + pose.getX());
            // System.out.println("PASS/Robot Y: " + pose.getY());
            // System.out.println("PASS/Target X: " + closestCenter.getX());
            // System.out.println("PASS/Target Y: " + closestCenter.getY());
            // System.out.println("PASS/Gate Start: " + gateStartX);
            // System.out.println("PASS/Gate End: " + gateEndX);
            // System.out.println("PASS/Red: " + RobotConstants.isRedAlliance());
            // System.out.println("PASS/AllianceFlip: " + allianceFlip);
            // System.out.println("PASS/Blue Right X: " + FieldConstants.RightTrench.getX());
            // System.out.println("PASS/Blue Right Y: " + FieldConstants.RightTrench.getY());
            // System.out.println("PASS/Blue Left X: " + FieldConstants.LeftTrench.getX());
            // System.out.println("PASS/Blue Left Y: " + FieldConstants.LeftTrench.getY());
            // System.out.println("PASS/Red Flip Right X: " + AllianceFlipUtil.forceApply(FieldConstants.RightTrench).getX());
            // System.out.println("PASS/Red Flip Right Y: " + AllianceFlipUtil.forceApply(FieldConstants.RightTrench).getY());
            // System.out.println("PASS/Red Flip Left X: " + AllianceFlipUtil.forceApply(FieldConstants.LeftTrench).getX());
            // System.out.println("PASS/Red Flip Left Y: " + AllianceFlipUtil.forceApply(FieldConstants.LeftTrench).getY());
            
            double distToStart = Math.abs(pose.getX() - gateStartX);
            double distToEnd = Math.abs(pose.getX() - gateEndX);
            boolean reversed = distToEnd < distToStart;


            double targetX = reversed ? gateEndX : gateStartX;
            double velocityX = targetBump?12:8; 
            velocityX = reversed ? -velocityX : velocityX;
            
            // el robot no cabe en trench a 45grados asi que lo pongo en 0 90 -90 y 180 
            Rotation2d targetRotation = targetBump?
                reversed?Rotation2d.fromDegrees(180):Rotation2d.fromDegrees(0):
                    AutoHelpers.snapRotation0(pose.getRotation());

            Command traversal = new FollowYLineSwerveRequestCommand(targetY, allianceFlip ? -velocityX : velocityX, targetRotation)
                .withTimeout(time);

            if (pose.getX() > gateStartX && pose.getX() < gateEndX) {
                return traversal;
            }

            Pose2d approachPose = new Pose2d(targetX, targetY, targetRotation);
            // Si preguntan porque le paso esos valores de 25cm y 25degrees es el margin error
            // ya no es necesario pero estan comentados por si falla cuando lo pruebe en la vida real y si falle
            return new InstantCommand(()->SmartDashboard.putBoolean("AutoPassCommand", true))
                .andThen(new PIDToPoseCommand(approachPose, Units.Centimeters.of(25.0), Units.Degrees.of(15)))
                .andThen(traversal)
                .finallyDo((interrupted) -> {
                    SmartDashboard.putBoolean("AutoPassCommand", false); 
                });
        },
        Set.of(Drive.mInstance));
}
    
}
