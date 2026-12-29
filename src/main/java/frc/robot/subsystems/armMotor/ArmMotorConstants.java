package frc.robot.subsystems.armMotor;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.KilogramSquareMeters;
import static edu.wpi.first.units.Units.Meters;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import frc.lib.io.MotorIOTalonFX;
import frc.lib.io.MotorIOTalonFX.MotorIOTalonFXConfig;
import frc.lib.io.MotorIOTalonFXSim;
import frc.lib.sim.PivotSim;
import frc.lib.sim.PivotSim.PivotSimConstants;
import frc.robot.Ports;
import frc.robot.Robot;

public class ArmMotorConstants {
	public static final double kGearing = 35.0;
	public static final double kKrakenX60FocKV = 0.124;

	// 0 deg is horizontal and 90 deg is straight up. Keep every angle well inside -180 to 180 deg, where the CANcoder wraps.
	public static final Angle kDeployAngle = Degrees.of(0.0);
	public static final Angle kRetractAngle = Degrees.of(90.0);
	public static final Angle kEpsilonThreshold = Degrees.of(3.0);

	// Only the code sim stops the arm at these two angles. The real motor doesn't know about them.
	public static final Angle kMinHardStop = Degrees.of(0.0);
	public static final Angle kMaxHardStop = Degrees.of(90.0);

	// Check these on the real arm before you use the button. With a wrong direction the arm runs away.
	// 1. Lift the arm by hand: ArmMotor/Position (deg) has to go up. If it goes down, change SensorDirection.
	// 2. Give the motor a small positive voltage: the arm has to go up. If it goes down, change Inverted.
	// 3. Hold the arm horizontal: the position has to be 0. This offset is in rotations, so set it to minus
	//    the degrees you read there divided by 360.
	private static final double kMagnetOffset = 0.0;

	private static TalonFXConfiguration getFXConfig() {
		TalonFXConfiguration config = new TalonFXConfiguration();

		config.Slot0.kP = 80.0;
		config.Slot0.kI = 0.0;
		config.Slot0.kD = 2.0;
		config.Slot0.kS = 0.0;
		config.Slot0.kG = 0.16;
		config.Slot0.kV = kKrakenX60FocKV * kGearing;
		config.Slot0.GravityType = GravityTypeValue.Arm_Cosine;

		// Setpoints use MotionMagicExpo: it follows these and ignores MotionMagicAcceleration
		config.MotionMagic.MotionMagicCruiseVelocity = 0.5;
		config.MotionMagic.MotionMagicExpo_kV = kKrakenX60FocKV * kGearing;
		config.MotionMagic.MotionMagicExpo_kA = 2.0;

		config.Voltage.PeakForwardVoltage = 12.0;
		config.Voltage.PeakReverseVoltage = -12.0;

		config.CurrentLimits.StatorCurrentLimitEnable = Robot.isReal();
		config.CurrentLimits.StatorCurrentLimit = 40.0;

		config.CurrentLimits.SupplyCurrentLimitEnable = Robot.isReal();
		config.CurrentLimits.SupplyCurrentLimit = 40.0;

		if (Robot.useRealIO()) {
			config.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RemoteCANcoder;
			config.Feedback.FeedbackRemoteSensorID = Ports.ARM_CANCODER.id;
			config.Feedback.SensorToMechanismRatio = 1.0;
		} else {
			// The code sim only moves the motor's rotor, not the CANcoder
			config.Feedback.SensorToMechanismRatio = kGearing;
		}

		config.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
		config.MotorOutput.NeutralMode = NeutralModeValue.Brake;

		return config;
	}

	public static CANcoderConfiguration getCANcoderConfig() {
		CANcoderConfiguration config = new CANcoderConfiguration();
		config.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 0.5;
		config.MagnetSensor.MagnetOffset = kMagnetOffset;
		config.MagnetSensor.SensorDirection = SensorDirectionValue.CounterClockwise_Positive;
		return config;
	}

	public static MotorIOTalonFXConfig getIOConfig() {
		MotorIOTalonFXConfig config = new MotorIOTalonFXConfig();
		config.mainID = Ports.ARM_MOTOR.id;
		config.mainBus = Ports.ARM_MOTOR.bus;
		config.mainName = Ports.ARM_MOTOR.name();
		config.mainConfig = getFXConfig();
		config.unit = Units.Degrees;
		config.time = Units.Seconds;
		return config;
	}

	/** Only for the code sim. The WPI Emulator has its own copy of these numbers in .wpiemu/robot.json. */
	public static PivotSimConstants getSimConstants() {
		PivotSimConstants constants = new PivotSimConstants();
		constants.gearing = kGearing;
		constants.momentOfInertia = KilogramSquareMeters.of(0.09);
		constants.armLength = Meters.of(0.3);
		constants.motor = DCMotor.getKrakenX60Foc(1);
		constants.mechanismMinHardStop = kMinHardStop;
		constants.mechanismMaxHardStop = kMaxHardStop;
		constants.mechanismStartPos = kRetractAngle;
		constants.simGravity = true;
		return constants;
	}

	public static MotorIOTalonFX getMotorIO() {
		if (Robot.useRealIO()) {
			return new MotorIOTalonFX(getIOConfig());
		} else {
			return new MotorIOTalonFXSim(getIOConfig(), new PivotSim(getSimConstants()));
		}
	}
}
