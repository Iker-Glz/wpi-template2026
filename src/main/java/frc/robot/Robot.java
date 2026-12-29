// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import java.util.HashMap;
import java.util.Map;
import java.util.function.BiConsumer;

import choreo.auto.AutoFactory;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.PowerDistribution;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Threads;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.lib.io.MotorIO.Setpoint;
import frc.lib.logging.LogUtil.GcStatsCollector;
import frc.lib.logging.LoggedTracer;
import frc.lib.util.Stopwatch;
import frc.robot.autos.Utils.AutoHelpers;
import frc.robot.autos.Utils.AutoModeSelector;
import org.littletonrobotics.frc2026.Mock.RobotState;
import frc.robot.controlboard.ControlBoard;
import frc.robot.subsystems.armMotor.ArmMotor;
import frc.robot.subsystems.canStatus.CanStatus;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.flywheelMotor.FlywheelMotor;
import frc.robot.subsystems.superstructure.Superstructure;
// import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.Vision;

import org.ironmaple.simulation.SimulatedArena;
import org.littletonrobotics.frc2026.FieldConstants;
import org.littletonrobotics.frc2026.Mock.Logger;
import org.littletonrobotics.frc2026.util.FullSubsystem;
import org.littletonrobotics.frc2026.util.PhoenixUtil;
import org.littletonrobotics.frc2026.util.geometry.AllianceFlipUtil;

import com.ctre.phoenix6.swerve.SwerveRequest;

public class Robot extends TimedRobot {
	private Command mAutonomousCommand;
	private AutoModeSelector mAutoModeSelector;
	private GcStatsCollector mGcStatsCollector = new GcStatsCollector();
	public static final Stopwatch autoTimer = new Stopwatch();
	private static String mPreviousAutoName;

	private final PowerDistribution pdp = new PowerDistribution(0, PowerDistribution.ModuleType.kCTRE);
	private int pdpLoopCounter = 0;

	/**
	 * True when this simulation runs inside the WPI Emulator (Overture-7421/wpi-emulator). The emulator
	 * launches the robot with its HALSim extension in HALSIM_EXTENSIONS and simulates the swerve,
	 * mechanisms, Limelights and fuel itself, on the real CAN IDs. The code's own simulators (MapleSim,
	 * MotorIOTalonFXSim, VisionIOLimelightSim) must stay off there, or both write the same CTRE sim
	 * states every loop.
	 */
	public static boolean isEmulated() {
		return EmulatorCheck.EMULATED;
	}

	/** Hardware IO classes: on the robot, and in the WPI Emulator, which simulates that hardware. */
	public static boolean useRealIO() {
		return isReal() || isEmulated();
	}

	/** Read on first use (after the HAL is up), so Robot's static init order can't freeze it to false. */
	private static final class EmulatorCheck {
		static final boolean EMULATED = detect();

		private static boolean detect() {
			String extensions = System.getenv("HALSIM_EXTENSIONS");
			return RobotBase.isSimulation() && extensions != null && extensions.toLowerCase().contains("wpiemu");
		}
	}


	@Override
	public void robotInit() {
		DataLogManager.start();
		DriverStation.startDataLog(DataLogManager.getLog());
		SmartDashboard.putBoolean("Robot/Emulated", isEmulated());
		Drive.mInstance.getGeneratedDrive().resetPose(new Pose2d(2.0, 1.0, new Rotation2d()));
		ControlBoard.mInstance.configureBindings();

		for (SubsystemBase s : new SubsystemBase[] {
			FlywheelMotor.mInstance,
			ArmMotor.mInstance,
			Drive.mInstance,
			Vision.mInstance,
			CanStatus.mInstance,
			Superstructure.mInstance,
		}) {
			SmartDashboard.putData(s);
		}

		RobotConstants.mAutoFactory = new AutoFactory(
				Drive.mInstance::getPose,
				Drive.mInstance.getGeneratedDrive()::resetPose,
				Drive.mInstance::followChoreoTrajectory,
				true,
				Drive.mInstance);

		mAutoModeSelector = new AutoModeSelector(RobotConstants.mAutoFactory);
		if (mAutoModeSelector.getSelectedCommand() != null) {
			mPreviousAutoName = mAutoModeSelector.getSelectedCommand().getName();
		}
		SmartDashboard.putData("Auto Mode Selector", mAutoModeSelector.getAutoChooser());
		
	}
	@Override
	public void simulationInit() {
		if (isEmulated()) {
			// The WPI Emulator owns the field and the start pose: leave odometry alone.
			return;
		}
		Drive.mInstance.getGeneratedDrive().resetPose(new Pose2d(2.0, 2.0, new Rotation2d()));

		boolean autoResetField = false; // dejar en falso

		if (autoResetField) {
            SimulatedArena.getInstance().resetFieldForAuto();
        }
	}
	@Override
	public void simulationPeriodic() {
		// SimulatedArena is already stepped every 5 ms by the MapleSim notifier in GeneratedDrivetrain;
		// stepping it here too made physics run 25% faster than real time from two threads.
	}

	@Override
	public void robotPeriodic() {
		LoggedTracer.reset();


		try {
			Threads.setCurrentThreadPriority(true, 4);
			double commandSchedulerStart = Timer.getTimestamp();
			CommandScheduler.getInstance().run();
			double commandSchedulerEnd = Timer.getTimestamp();
			LoggedTracer.record("Commands");
			FullSubsystem.runAllPeriodicAfterScheduler();
			LoggedTracer.record("PeriodicAfterScheduler");
			PhoenixUtil.refreshAll();
			LoggedTracer.record("PhoenixRefresh");
			Drive.mInstance.updateAutoTurboWindow();
			mGcStatsCollector.update();
			outputRobotTelemetry();
			String selectedAutoName = mAutoModeSelector.getAutoChooser().selectedCommand().getName();
			SmartDashboard.putBoolean("auto/autoSelected", !selectedAutoName.equals("Nothing") && !selectedAutoName.isEmpty());

			Threads.setCurrentThreadPriority(false, 0);
		} catch (Exception e) {
			System.out.println(e.toString());
			SmartDashboard.putString("Logged Robot/Latest Error", e.getMessage());
			throw e;
		}
	}

	/** Match, controller and battery info for the dashboard. */
	private void outputRobotTelemetry() {
		Shift.updateDashboard();
		SmartDashboard.putBoolean("Alliance", !RobotConstants.isRedAlliance());

		boolean driverConnected = DriverStation.isJoystickConnected(0);
		boolean operatorConnected = DriverStation.isJoystickConnected(1);
		SmartDashboard.putBoolean("Controls/driverConnected", driverConnected);
		SmartDashboard.putBoolean("Controls/operatorConnected", operatorConnected);
		SmartDashboard.putBoolean("Controls/bothConnected", driverConnected && operatorConnected);

		double batteryVoltage = RobotController.getBatteryVoltage();
		SmartDashboard.putNumber("Logged Robot/battery", batteryVoltage);
		SmartDashboard.putNumber("Logged Robot/battery voltage", batteryVoltage);
		SmartDashboard.putBoolean("Logged Robot/battery good", batteryVoltage > RobotConstants.kBatteryGoodVoltage);

		// Reading every channel is slow, so don't do it every loop
		if (++pdpLoopCounter >= RobotConstants.kPdpLogEveryNLoops) {
			pdpLoopCounter = 0;
			SmartDashboard.putNumber("Logged Robot/battery spend", pdp.getTotalCurrent());
			double[] channelCurrents = pdp.getAllCurrents();
			for (int channel = 0; channel < channelCurrents.length; channel++) {
				SmartDashboard.putNumber("Logged Robot/PDH/Channel " + channel, channelCurrents[channel]);
			}
			SmartDashboard.putNumberArray("Logged Robot/PDH/Channel Currents", channelCurrents);
		}
	}

	@Override
	public void autonomousInit() {
		mAutonomousCommand = mAutoModeSelector.getSelectedCommand();
		autoTimer.start();

		if (mAutonomousCommand != null) {
			mAutonomousCommand.schedule();
		}

		Drive.mInstance.setSafetyEnabled(false);
		Drive.mInstance.startAutoTurboWindowIfEnabled();
	}

	@Override
	public void autonomousPeriodic() {
	}

	@Override
	public void autonomousExit() {
		mAutoModeSelector.getAutoChooser().select("Nothing");

		// Ends the mechanism commands that the auto's event markers started, so teleop starts clean
		CommandScheduler.getInstance().cancelAll();

		autoTimer.reset();
	}

	@Override
	public void teleopInit() {
		if (mAutonomousCommand != null) {
			mAutonomousCommand.cancel();
		}

		CommandScheduler.getInstance().clearComposedCommands();

		Drive.mInstance.setSwerveRequest(new SwerveRequest.ApplyFieldSpeeds());

		if(DriverStation.getMatchTime() > 5.0){
			Shift.isPracticeMatch = true;
		}
	}

	@Override
	public void disabledPeriodic() {
	
	}
	@Override
	public void testInit() {
		if (mAutonomousCommand != null) {
			mAutonomousCommand.cancel();
		}
		CommandScheduler.getInstance().clearComposedCommands();
		CommandScheduler.getInstance().cancelAll();
		Drive.mInstance.setSwerveRequest(new SwerveRequest.ApplyFieldSpeeds());
		Shift.isPracticeMatch = true;
	}

	@Override
	public void testPeriodic() {
	}
}
