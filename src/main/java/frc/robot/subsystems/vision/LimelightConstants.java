package frc.robot.subsystems.vision;

import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.Vector;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import frc.lib.bases.LimelightSubsystem.LimelightConfig;
import frc.lib.io.VisionIOLimelight;
import frc.lib.io.VisionIOLimelightSim;
import frc.robot.Robot;
import frc.robot.RobotConstants;

public class LimelightConstants {
	public static final int kEnabledPipeline = 0;
	public static final int kDisabledPipeline = 1;
	public static final Vector<N3> enabledVisionStdDevs = VecBuilder.fill(0.3, 0.3, 0.3);
	public static final double kMinTagDistMeters = 0.5; // safety measure
	public static final double kMaxTagDistMeters = 3.5; // safety measure

	// Array of Limelight configurations
	public static final LimelightConfig[] kLimelightConfigs;

	static {
		kLimelightConfigs = new LimelightConfig[3];
		
		//(x,y,z) (front,left,up)
		//x,y,z) (roll,pitch,yaw)

		// Shooter
		kLimelightConfigs[0] = createConfig(
			"limelight-shooter",
			new Pose3d(
				new Translation3d(Units.Inches.of(-12.591940), Units.Inches.of(0), Units.Inches.of(7.876326)),
				new Rotation3d(Units.Degree.of(0), Units.Degree.of(60), Units.Degree.of(180))
			)
		);
		
		
		
		// right
		kLimelightConfigs[1] = createConfig(
			"limelight-right",
			new Pose3d(
				new Translation3d(Units.Inches.of(4.139659), Units.Inches.of(-12.684111), Units.Inches.of(8.859733)),
				new Rotation3d(Units.Degree.of(0), Units.Degree.of(30.0), Units.Degree.of(-90.0))
			)
		);
		
		// left
		kLimelightConfigs[2] = createConfig(
			"limelight-left",
			new Pose3d(
				new Translation3d(Units.Inches.of(4.139659), Units.Inches.of(12.684111), Units.Inches.of(8.859733)),
				new Rotation3d(Units.Degree.of(0), Units.Degree.of(30.0), Units.Degree.of(90.0))
			)
		);
		
	}

	private static LimelightConfig createConfig(String name, Pose3d robotToCameraOffset) {
		LimelightConfig config = new LimelightConfig();
		config.name = name;
		config.robotToCameraOffset = robotToCameraOffset;
		config.aprilTagVisionStdDevs = enabledVisionStdDevs;
		return config;
	}

	public static final VisionIOLimelight getVisionIO() {
		if (Robot.useRealIO()) {
			return new VisionIOLimelight();
		} else {
			return new VisionIOLimelightSim();
		}
	}

	public static final int agreedHeadingUpdatesThreshold = 100;
	//public static final Angle agreedHeadingUpdateEpsilon = Units.Degrees.of(2.0);
	public static final int agreedTranslationUpdatesThreshold = 100;
	public static final Distance agreedTranslationUpdateEpsilon = Units.Centimeters.of(10.0);
}