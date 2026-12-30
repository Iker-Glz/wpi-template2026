package frc.robot.subsystems.vision;

import java.util.ArrayList;
import java.util.List;

import org.littletonrobotics.frc2026.FieldConstants;

import edu.wpi.first.math.Vector;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.units.Units;
import frc.lib.util.LimelightHelpers.PoseEstimate;

/** Decides which Limelight pose estimates are safe to fuse and how much to trust them. The limits live in {@link LimelightConstants}. */
public final class VisionFilter {
	public enum RejectReason {
		NONE,
		NO_DATA,
		TAG_COUNT,
		TAG_DISTANCE,
		AMBIGUITY,
		EXCESSIVE_MOTION,
		OUT_OF_FIELD,
		ODOMETRY_DISAGREEMENT,
		CAMERA_DISAGREEMENT
	}

	// Loading the field layout is slow. Static so it happens in the first loop after boot, not when the
	// first tag shows up.
	private static final double kFieldLengthMeters = FieldConstants.fieldLength;
	private static final double kFieldWidthMeters = FieldConstants.fieldWidth;

	private VisionFilter() {}

	/**
	 * Runs every check that needs only one camera.
	 *
	 * @param lastExcessiveMotionTimeSec last FPGA time the robot was over the motion limits. Frames
	 *     captured before it are rejected, even if they arrive once the robot has slowed down.
	 */
	public static RejectReason checkEstimate(
			PoseEstimate estimate, int minTagNum, double lastExcessiveMotionTimeSec) {
		if (estimate == null) {
			return RejectReason.NO_DATA;
		}
		if (estimate.tagCount < minTagNum) {
			return RejectReason.TAG_COUNT;
		}
		if (!isWithin(
				estimate.avgTagDist, LimelightConstants.kMinTagDistMeters, LimelightConstants.kMaxTagDistMeters)) {
			return RejectReason.TAG_DISTANCE;
		}
		if (getSingleTagAmbiguity(estimate) > LimelightConstants.kMaxSingleTagAmbiguity) {
			return RejectReason.AMBIGUITY;
		}
		if (estimate.timestampSeconds <= lastExcessiveMotionTimeSec) {
			return RejectReason.EXCESSIVE_MOTION;
		}
		if (!isInsideField(estimate.pose)) {
			return RejectReason.OUT_OF_FIELD;
		}
		return RejectReason.NONE;
	}

	public static boolean isMotionExcessive(ChassisSpeeds speeds) {
		return Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond)
						> LimelightConstants.kMaxLinearVelocity.in(Units.MetersPerSecond)
				|| Math.abs(speeds.omegaRadiansPerSecond)
						> LimelightConstants.kMaxAngularVelocity.in(Units.RadiansPerSecond);
	}

	public static boolean isInsideField(Pose2d pose) {
		return isWithin(pose.getX(), 0.0, kFieldLengthMeters)
				&& isWithin(pose.getY(), 0.0, kFieldWidthMeters);
	}

	/** Several tags can't all be ambiguous at once, so they are trusted over a single one. */
	public static boolean isMultiTag(PoseEstimate estimate) {
		return estimate.tagCount >= 2;
	}

	/** Ambiguity of the only tag in view. 0 with several tags or if the Limelight did not send it. */
	public static double getSingleTagAmbiguity(PoseEstimate estimate) {
		if (isMultiTag(estimate) || estimate.rawFiducials.length == 0 || estimate.rawFiducials[0] == null) {
			return 0.0;
		}
		return estimate.rawFiducials[0].ambiguity;
	}

	/** Std devs for the drivetrain pose estimator: they grow with the distance squared. */
	public static Vector<N3> getStdDevs(PoseEstimate estimate) {
		double distance = Math.max(estimate.avgTagDist, 1.0); // up close the error stops shrinking
		Vector<N3> stdDevsAtOneMeter =
				isMultiTag(estimate) ? LimelightConstants.kMultiTagVisionStdDevs : LimelightConstants.enabledVisionStdDevs;
		return stdDevsAtOneMeter.times(distance * distance);
	}

	/**
	 * True if the estimate is close to where odometry says the robot was. A flipped tag puts both the
	 * position and the heading somewhere else, and the gyro shows it.
	 *
	 * @param odometryPose drivetrain pose when the frame was captured
	 */
	public static boolean agreesWithOdometry(Pose2d visionPose, Pose2d odometryPose) {
		return visionPose.getTranslation().getDistance(odometryPose.getTranslation())
						<= LimelightConstants.kMaxOdometryDistanceError.in(Units.Meters)
				&& Math.abs(visionPose.getRotation().minus(odometryPose.getRotation()).getRadians())
						<= LimelightConstants.kMaxOdometryHeadingError.in(Units.Radians);
	}

	/** One camera's vote, already moved to the instant being compared. */
	private record Vote(Translation2d translation, boolean multiTag) {}

	/**
	 * True if the estimate loses the vote between cameras. With three cameras, the two that agree outvote
	 * the third. If no two cameras agree, only the most trusted one is kept: one that sees several tags,
	 * or else the closest to odometry.
	 *
	 * @param estimates one entry per camera, null when that camera has nothing to compare
	 * @param fieldVelocity robot velocity in m/s. The cameras capture at different times, so each pose is
	 *     moved to the same instant before comparing.
	 * @param odometryPose drivetrain pose when the frame of {@code estimate} was captured
	 */
	public static boolean disagreesWithOtherCameras(
			PoseEstimate estimate,
			List<PoseEstimate> estimates,
			Translation2d fieldVelocity,
			Pose2d odometryPose) {
		Vote vote = new Vote(estimate.pose.getTranslation(), isMultiTag(estimate));
		List<Vote> votes = new ArrayList<>();
		votes.add(vote);
		for (PoseEstimate other : estimates) {
			if (other == null || other == estimate) {
				continue;
			}
			double dt = estimate.timestampSeconds - other.timestampSeconds;
			if (Math.abs(dt) > LimelightConstants.kMaxCameraTimeDifference.in(Units.Seconds)) {
				continue; // old frame, for example from a camera that disconnected
			}
			votes.add(new Vote(other.pose.getTranslation().plus(fieldVelocity.times(dt)), isMultiTag(other)));
		}

		int agree = countAgreeing(vote, votes);
		int disagree = votes.size() - 1 - agree;
		if (disagree <= agree) {
			return false;
		}
		for (Vote rival : votes) {
			int rivalAgree = countAgreeing(rival, votes);
			if (rivalAgree > agree
					|| (rivalAgree == agree && isMoreTrusted(rival, vote, odometryPose.getTranslation()))) {
				return true;
			}
		}
		return false;
	}

	private static int countAgreeing(Vote vote, List<Vote> votes) {
		int agree = 0;
		for (Vote other : votes) {
			if (other != vote
					&& other.translation.getDistance(vote.translation) <= LimelightConstants.kDistPosToleranceMeters) {
				agree++;
			}
		}
		return agree;
	}

	private static boolean isMoreTrusted(Vote a, Vote b, Translation2d odometry) {
		if (a.multiTag != b.multiTag) {
			return a.multiTag;
		}
		return a.translation.getDistance(odometry) < b.translation.getDistance(odometry);
	}

	/** NaN is never within the range. */
	private static boolean isWithin(double value, double min, double max) {
		return value >= min && value <= max;
	}
}
