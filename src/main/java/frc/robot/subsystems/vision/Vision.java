package frc.robot.subsystems.vision;

import java.util.Arrays;

import edu.wpi.first.cameraserver.CameraServer;
import edu.wpi.first.cscore.HttpCamera;
import edu.wpi.first.cscore.HttpCamera.HttpCameraKind;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.lib.bases.LimelightSubsystem;
import frc.lib.bases.LimelightSubsystem.LimelightConfig;
import frc.lib.io.VisionIOLimelight;
import frc.robot.LimelightHelpers;
import frc.robot.Robot;

public class Vision extends SubsystemBase {
	public static final Vision mInstance = new Vision();

	private int hwCounter = 0;

	// si el heartbeat no cambia en este tiempo la limelight esta desconectada
	private static final double kHeartbeatTimeoutSec = 0.5;

	private final LimelightSubsystem<VisionIOLimelight>[] limelights;
	private final double[] lastHeartbeat;
	private final double[] lastHeartbeatChangeTime;

	@SuppressWarnings("unchecked")
	private Vision() {
		// Initialize array of Limelights
		limelights = (LimelightSubsystem<VisionIOLimelight>[]) 
			new LimelightSubsystem[LimelightConstants.kLimelightConfigs.length];
		
		for (int i = 0; i < LimelightConstants.kLimelightConfigs.length; i++) {
			limelights[i] = new LimelightSubsystem<>(
				LimelightConstants.kLimelightConfigs[i],
				LimelightConstants.getVisionIO()
			);
		}

		lastHeartbeat = new double[limelights.length];
		lastHeartbeatChangeTime = new double[limelights.length];

		// ver los streams de las limelights en el dashboard
		if (Robot.isReal()) {
			for (LimelightConfig config : LimelightConstants.kLimelightConfigs) {
				CameraServer.addCamera(new HttpCamera(
					config.name,
					"http://" + config.name + ".local:5800/stream.mjpg",
					HttpCameraKind.kMJPGStreamer));
			}
		}
	}

	@Override
	public void periodic() {
		try {
			for (LimelightSubsystem<VisionIOLimelight> limelight : limelights) {
				limelight.periodic();
			}

			int numStableCameras = getNumStableCameras();
			SmartDashboard.putNumber("Vision/Num Stable Cameras", numStableCameras);
			SmartDashboard.putBoolean("Vision/Any Camera Stable", numStableCameras > 0);

			publishConnectionStatus();

			// who is this json
			// json esta muy grande no lo voy a meter a 50hz
			if (++hwCounter >= 25) {   // ~2 Hz
				hwCounter = 0;
				publishHardwareReports();
			}
		} catch (Exception e) {
			SmartDashboard.putNumber("Vision/Crash", Timer.getFPGATimestamp());
			SmartDashboard.putString("Vision/Crash Exception", String.valueOf(e.getMessage()));
			SmartDashboard.putString("Vision/Crash Stacktrace", Arrays.toString(e.getStackTrace()));
		}
	}

	private void publishConnectionStatus() {
		boolean allConnected = true;
		double now = Timer.getFPGATimestamp();
		for (int i = 0; i < limelights.length; i++) {
			String name = limelights[i].getName();
			double hb = LimelightHelpers.getHeartbeat(name);
			if (hb != lastHeartbeat[i]) {
				lastHeartbeat[i] = hb;
				lastHeartbeatChangeTime[i] = now;
			}
			boolean connected = now - lastHeartbeatChangeTime[i] < kHeartbeatTimeoutSec;
			SmartDashboard.putBoolean("Vision/Connected/" + name, connected);
			allConnected &= connected;
		}
		SmartDashboard.putBoolean("Vision/Connected/All Connected", allConnected);
	}

	private void publishHardwareReports() {
		for (LimelightSubsystem<VisionIOLimelight> limelight : limelights) {
			String name = limelight.getName();

			// double[] hw = LimelightHelpers.getLimelightNTDoubleArray(name, "hw");
			LimelightHelpers.LimelightResults results = LimelightHelpers.getLatestResults(name);
			if (results == null || results.error != null || results.hardware == null) {
			    continue;   // lo ultimo actualiado lo dejamos
			}
			var hw = results.hardware;
			String base = "Vision/" + name + "/hw/";
			SmartDashboard.putNumber(base + "cpu", hw.cpuUsage);
			SmartDashboard.putNumber(base + "ram", hw.ramUsage);
			SmartDashboard.putNumber(base + "temp", hw.temperature);
			SmartDashboard.putNumber(base + "diskFree", hw.diskFree);
			SmartDashboard.putNumber(base + "diskTotal", hw.diskTotal);
			SmartDashboard.putString(base + "cid", hw.cameraId == null ? "" : hw.cameraId);
		}
	}

	public Pose2d getMostRecentPose() {
		Time maxTime = Units.Seconds.of(0.0);
		Pose2d mostRecentPose = new Pose2d();
		
		for (LimelightSubsystem<VisionIOLimelight> limelight : limelights) {
			Time currentTime = limelight.io.getLatestEstimateTime();
			if (currentTime.gt(maxTime)) {
				maxTime = currentTime;
				mostRecentPose = limelight.io.getLatestEstimate();
			}
		}
		
		return mostRecentPose;
	}

	public Time getLastUpdateTime() {
		Time maxTime = Units.Seconds.of(0.0);
		
		for (LimelightSubsystem<VisionIOLimelight> limelight : limelights) {
			Time currentTime = limelight.io.getLatestEstimateTime();
			if (currentTime.gt(maxTime)) {
				maxTime = currentTime;
			}
		}
		
		return maxTime;
	}

	public Pose2d getLatestUpdate() {
		return getMostRecentPose();
	}

	public int getNumStableCameras() {
		int count = 0;
		for (LimelightSubsystem<VisionIOLimelight> limelight : limelights) {
			if (limelight.getPoseStable()) {
				count++;
			}
		}
		return count;
	}

	public boolean anyPoseStable() {
		for (LimelightSubsystem<VisionIOLimelight> limelight : limelights) {
			if (limelight.getPoseStable()) {
				return true;
			}
		}
		return false;
	}

	public boolean allPosesStable() {
		for (LimelightSubsystem<VisionIOLimelight> limelight : limelights) {
			if (!limelight.getPoseStable()) {
				return false;
			}
		}
		return true;
	}
	
	public void disableAll(boolean disable) {
		for (LimelightSubsystem<VisionIOLimelight> limelight : limelights) {
			limelight.disable(disable);
		}
	}
	
	// Get a specific Limelight by index if needed
	public LimelightSubsystem<VisionIOLimelight> getLimelight(int index) {
		if (index >= 0 && index < limelights.length) {
			return limelights[index];
		}
		return null;
	}
	
	// Get all Limelights
	public LimelightSubsystem<VisionIOLimelight>[] getLimelights() {
		return limelights;
	}
}