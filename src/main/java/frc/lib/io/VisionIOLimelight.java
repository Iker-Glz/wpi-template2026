package frc.lib.io;

import org.littletonrobotics.frc2026.Mock.Logger;

import com.ctre.phoenix6.Utils;

import edu.wpi.first.math.Vector;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.lib.bases.LimelightSubsystem.LimelightConfig;
import frc.lib.util.LimelightHelpers;
import frc.lib.util.LimelightHelpers.PoseEstimate;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.vision.LimelightConstants;
import frc.robot.subsystems.vision.VisionFilter;
import frc.robot.subsystems.vision.VisionFilter.RejectReason;

public class VisionIOLimelight extends VisionIO {
	private Pose2d latestEstimate = new Pose2d();
	private Time latestEstimateTime = Units.Seconds.of(0.0);
	private PoseEstimate pendingEstimate = null;
	private PoseEstimate lastValidEstimate = null;
	private double lastFrameTimeSec = Double.NaN;
	private double lastExcessiveMotionTimeSec = Double.NEGATIVE_INFINITY;
	private LimelightConfig config = new LimelightConfig();
	protected StructPublisher<Pose2d> mt2 = NetworkTableInstance.getDefault()
			.getTable("SmartDashboard/Vision")
			.getStructTopic("MT2 Pose", Pose2d.struct)
			.publish();

	protected StructPublisher<Pose2d> mt = NetworkTableInstance.getDefault()
			.getTable("SmartDashboard/Vision")
			.getStructTopic("MT Pose", Pose2d.struct)
			.publish();

	/**
	 * Runs the single-camera checks. An estimate that passes is held as pending until {@link
	 * frc.robot.subsystems.vision.Vision} has compared it with odometry and the other cameras.
	 */
	@Override
	public void setLatestEstimate(PoseEstimate poseEstimate, int minTagNum) {
		// NetworkTables keeps returning the last frame until the camera sends another one. Fusing it again
		// would count the same measurement twice.
		if (poseEstimate != null && poseEstimate.timestampSeconds == lastFrameTimeSec) {
			return;
		}

		RejectReason reason = VisionFilter.checkEstimate(poseEstimate, minTagNum, lastExcessiveMotionTimeSec);
		if (reason == RejectReason.NONE) {
			pendingEstimate = poseEstimate;
			lastValidEstimate = poseEstimate;
		} else {
			rejectPendingEstimate(reason);
		}

		if (poseEstimate == null) {
			SmartDashboard.putNumber(config.name + "/Tag Count", -1);
			return;
		}
		lastFrameTimeSec = poseEstimate.timestampSeconds;
		SmartDashboard.putNumber(config.name + "/FGPA Timestamp", Timer.getFPGATimestamp());
		SmartDashboard.putNumber(config.name + "/Tag Count", poseEstimate.tagCount);
		Logger.recordOutput("Limelights/"+config.name, poseEstimate.pose);
		// SmartDashboard.putNumber(config.name + "/Tag Area", poseEstimate.avgTagArea);
		SmartDashboard.putNumber(config.name + "/Tag Dist", poseEstimate.avgTagDist);
		SmartDashboard.putNumber(config.name + "/Ambiguity", VisionFilter.getSingleTagAmbiguity(poseEstimate));
		// SmartDashboard.putNumber(config.name + "/Timestamp", poseEstimate.timestampSeconds);
		// SmartDashboard.putNumber(config.name + "/Phoenix Timestamp", Utils.getCurrentTimeSeconds());
		
		SmartDashboard.putNumber(
				config.name + "/Estimate to FGPA Timestamp", Utils.fpgaToCurrentTime(poseEstimate.timestampSeconds));
	}

	/** A new estimate that passed this camera's own checks and is not fused yet, or null. */
	public PoseEstimate getPendingEstimate() {
		return pendingEstimate;
	}

	/**
	 * This camera's last frame if it was not rejected, or null. It stays after being fused, because the
	 * cameras are not synchronized and rarely have a new frame in the same loop.
	 */
	public PoseEstimate getLastValidEstimate() {
		return lastValidEstimate;
	}

	/** Sends the pending estimate to the drivetrain pose estimator. */
	public void fusePendingEstimate() {
		PoseEstimate poseEstimate = pendingEstimate;
		pendingEstimate = null;

		latestEstimate = poseEstimate.pose;
		latestEstimateTime = Units.Seconds.of(poseEstimate.timestampSeconds);
		mt2.set(poseEstimate.pose);

		Vector<N3> stdDevs = VisionFilter.getStdDevs(poseEstimate);
		Drive.mInstance.addVisionUpdate(
				poseEstimate.pose, Units.Seconds.of(poseEstimate.timestampSeconds), stdDevs);
		SmartDashboard.putNumber(config.name + "/Std Dev XY", stdDevs.get(0));
		publishRejectReason(RejectReason.NONE);
	}

	/** Drops the pending estimate without fusing it. It no longer votes against the other cameras. */
	public void rejectPendingEstimate(RejectReason reason) {
		pendingEstimate = null;
		lastValidEstimate = null;
		publishRejectReason(reason);
	}

	private void publishRejectReason(RejectReason reason) {
		SmartDashboard.putString(config.name + "/Reject Reason", reason.name());
	}

	public Pose2d getLatestEstimate() {
		return latestEstimate;
	}

	public Time getLatestEstimateTime() {
		return latestEstimateTime;
	}

	@Override
	public void update() {
		updateGyro();
		if (VisionFilter.isMotionExcessive(Drive.mInstance.getRobotRelativeSpeeds())) {
			lastExcessiveMotionTimeSec = Timer.getFPGATimestamp();
		}
		setLatestEstimate(
				LimelightHelpers.getBotPoseEstimate_wpiBlue(config.name), LimelightConstants.kMinTagCount);

		SmartDashboard.putBoolean(config.name + "/Disabled", disabled);
	}

	@Override
	public void disable(boolean disable) {
		super.disable(disable);

		if (disabled) {
			LimelightHelpers.setPipelineIndex(config.name, LimelightConstants.kDisabledPipeline);
		} else {
			LimelightHelpers.setPipelineIndex(config.name, LimelightConstants.kEnabledPipeline);
		}
	}

	private void updateGyro() {

		// Rotation2d theta = Drive.mInstance.getRawGyroYaw();
		Rotation2d theta = Drive.mInstance.getPose().getRotation();
		LimelightHelpers.SetRobotOrientation(config.name, theta.getDegrees(), 0, 0, 0, 0, 0);
		//System.out.println("update gyro");
	}

	public void updateConfig(LimelightConfig config) {
		this.config = config;
	}
}
