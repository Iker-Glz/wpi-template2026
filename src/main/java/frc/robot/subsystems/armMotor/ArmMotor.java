package frc.robot.subsystems.armMotor;

import static edu.wpi.first.units.Units.Degrees;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.CANcoder;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.lib.bases.ServoMotorSubsystem;
import frc.lib.io.MotorIO.Setpoint;
import frc.lib.io.MotorIOTalonFX;
import frc.robot.Ports;

public class ArmMotor extends ServoMotorSubsystem<MotorIOTalonFX> {
	public static final Setpoint DEPLOY = Setpoint.withMotionMagicSetpoint(ArmMotorConstants.kDeployAngle);
	public static final Setpoint RETRACT = Setpoint.withMotionMagicSetpoint(ArmMotorConstants.kRetractAngle);
	public static final Setpoint IDLE = Setpoint.withCoastSetpoint();

	public static final ArmMotor mInstance = new ArmMotor();

	private final CANcoder armCANcoder;

	private ArmMotor() {
		super(ArmMotorConstants.getMotorIO(), "ArmMotor", ArmMotorConstants.kEpsilonThreshold);
		armCANcoder = new CANcoder(Ports.ARM_CANCODER.id, new CANBus(Ports.ARM_CANCODER.bus));
		armCANcoder.getConfigurator().apply(ArmMotorConstants.getCANcoderConfig());
	}

	/**
	 * Deploys the arm while the command runs, then brings it back and holds it there. The motor keeps that
	 * last setpoint, so once the arm has been used it goes back there every time you enable the robot.
	 */
	public Command deployCommand() {
		return startEnd(() -> applySetpoint(DEPLOY), () -> applySetpoint(RETRACT)).withName(name + "/Deploy");
	}

	@Override
	public void outputTelemetry() {
		SmartDashboard.putNumber(name + "/Position (deg)", getPosition().in(Degrees));
		SmartDashboard.putNumber(name + "/Setpoint (deg)", getSetpointDoubleInUnits());
		SmartDashboard.putBoolean(name + "/At Setpoint", nearPositionSetpoint());
		super.outputTelemetry();
	}
}
