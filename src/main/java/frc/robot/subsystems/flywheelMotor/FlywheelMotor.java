package frc.robot.subsystems.flywheelMotor;

import static edu.wpi.first.units.Units.RotationsPerSecond;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.lib.bases.FlywheelMotorSubsystem;
import frc.lib.io.MotorIO.Setpoint;
import frc.lib.io.MotorIOTalonFX;

public class FlywheelMotor extends FlywheelMotorSubsystem<MotorIOTalonFX> {
	public static final Setpoint RUN = Setpoint.withVelocitySetpoint(FlywheelMotorConstants.kRunVelocity);
	public static final Setpoint IDLE = Setpoint.withCoastSetpoint();

	public static final FlywheelMotor mInstance = new FlywheelMotor();

	private FlywheelMotor() {
		super(FlywheelMotorConstants.getMotorIO(), "FlywheelMotor", FlywheelMotorConstants.kEpsilonThreshold);
	}

	public Command runCommand() {
		return startEnd(() -> applySetpoint(RUN), () -> applySetpoint(IDLE)).withName(name + "/Run");
	}

	@Override
	public void outputTelemetry() {
		SmartDashboard.putNumber(name + "/Velocity (rps)", getVelocity().in(RotationsPerSecond));
		SmartDashboard.putNumber(name + "/Setpoint (rps)", RotationsPerSecond.fromBaseUnits(getSetpoint().baseUnits));
		SmartDashboard.putBoolean(name + "/Spun Up", spunUp());
		super.outputTelemetry();
	}
}
