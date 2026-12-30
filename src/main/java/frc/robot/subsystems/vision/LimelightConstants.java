package frc.robot.subsystems.vision;

import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.Vector;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.Time;
import frc.lib.bases.LimelightSubsystem.LimelightConfig;
import frc.lib.io.VisionIOLimelight;
import frc.lib.io.VisionIOLimelightSim;
import frc.robot.Robot;
import frc.robot.RobotConstants;

public class LimelightConstants {
	public static final int kEnabledPipeline = 0;
	public static final int kDisabledPipeline = 1;
	// Vision std devs (x meters, y meters, heading radians) at 1 m from the tags. They grow with the
	// distance squared. Bigger means less trust.
	public static final Vector<N3> enabledVisionStdDevs = VecBuilder.fill(0.3, 0.3, 0.3); // 1 tag
	public static final Vector<N3> kMultiTagVisionStdDevs =
			VecBuilder.fill(0.15, 0.15, Units.Degrees.of(6.0).in(Units.Radians)); // 2 or more tags
	public static final double kMinTagDistMeters = 0.1; // safety measure
	public static final double kMaxTagDistMeters = 4.5; // safety measure
	public static final double kDistPosToleranceMeters = 0.2; // distance tolerance beetween 2 pose estimates
	public static final int kMinTagCount = 1;
	// Faster than this the image is blurred and the latency error is too big
	public static final LinearVelocity kMaxLinearVelocity = Units.MetersPerSecond.of(5.0);
	public static final AngularVelocity kMaxAngularVelocity = Units.DegreesPerSecond.of(360.0);
	// Single tag only: above this the tag could be facing either of two ways
	public static final double kMaxSingleTagAmbiguity = 0.3; // cambiar si la pos esta mal
	// Single tag only: an estimate farther than this from odometry is rejected
	public static final Distance kMaxOdometryDistanceError = Units.Meters.of(1.0);
	public static final Angle kMaxOdometryHeadingError = Units.Degrees.of(15.0);
	// After this many of those rejections without a good frame, odometry is the wrong one
	public static final int kMaxOdometryRejections = 30;
	// Only frames captured this close together are compared between cameras
	public static final Time kMaxCameraTimeDifference = Units.Seconds.of(0.1);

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