package frc.robot.subsystems.flywheelMotor;

import static edu.wpi.first.units.Units.RotationsPerSecond;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.AngularVelocity;
import frc.lib.io.MotorIOTalonFX;
import frc.lib.io.MotorIOTalonFX.MotorIOTalonFXConfig;
import frc.lib.io.MotorIOTalonFXSim;
import frc.lib.sim.RollerSim;
import frc.lib.sim.RollerSim.RollerSimConstants;
import frc.robot.Ports;
import frc.robot.Robot;

public class FlywheelMotorConstants {
	public static final double kGearing = 1.0;
	public static final double kKrakenX60FocKV = 0.124;

	public static final AngularVelocity kRunVelocity = RotationsPerSecond.of(50.0);
	public static final AngularVelocity kEpsilonThreshold = RotationsPerSecond.of(1.0);

	private static TalonFXConfiguration getFXConfig() {
		TalonFXConfiguration config = new TalonFXConfiguration();

		config.Slot1.kP = 0.3;
		config.Slot1.kI = 0.0;
		config.Slot1.kD = 0.0;
		config.Slot1.kS = 0.0;
		config.Slot1.kV = kKrakenX60FocKV * kGearing;
		config.Slot1.kA = 0.0;

		config.Voltage.PeakForwardVoltage = 12.0;
		config.Voltage.PeakReverseVoltage = -12.0;

		config.CurrentLimits.StatorCurrentLimitEnable = Robot.isReal();
		config.CurrentLimits.StatorCurrentLimit = 70.0;

		config.CurrentLimits.SupplyCurrentLimitEnable = Robot.isReal();
		config.CurrentLimits.SupplyCurrentLimit = 40.0;

		config.Feedback.SensorToMechanismRatio = kGearing;

		config.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
		config.MotorOutput.NeutralMode = NeutralModeValue.Coast;

		return config;
	}

	public static MotorIOTalonFXConfig getIOConfig() {
		MotorIOTalonFXConfig config = new MotorIOTalonFXConfig();
		config.mainID = Ports.FLYWHEEL_MOTOR.id;
		config.mainBus = Ports.FLYWHEEL_MOTOR.bus;
		config.mainName = Ports.FLYWHEEL_MOTOR.name();
		config.mainConfig = getFXConfig();
		config.unit = Units.Rotations;
		config.time = Units.Seconds;

		config.followerIDs = new int[] {Ports.FLYWHEEL_FOLLOWER.id};
		config.followerBuses = new String[] {Ports.FLYWHEEL_FOLLOWER.bus};
		config.followerNames = new String[] {Ports.FLYWHEEL_FOLLOWER.name()};
		config.followerOpposeMain = new MotorAlignmentValue[] {MotorAlignmentValue.Opposed};
		config.followerConfig = getFXConfig();

		return config;
	}

	public static RollerSimConstants getSimConstants() {
		RollerSimConstants constants = new RollerSimConstants();
		constants.gearing = kGearing;
		constants.momentOfInertia = 0.004;
		constants.motor = DCMotor.getKrakenX60Foc(1 + getIOConfig().followerIDs.length);
		return constants;
	}

	public static MotorIOTalonFX getMotorIO() {
		if (Robot.useRealIO()) {
			return new MotorIOTalonFX(getIOConfig());
		} else {
			return new MotorIOTalonFXSim(getIOConfig(), new RollerSim(getSimConstants()));
		}
	}
}
