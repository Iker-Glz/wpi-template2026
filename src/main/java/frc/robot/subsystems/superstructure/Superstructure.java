package frc.robot.subsystems.superstructure;

import java.util.function.Supplier;

import org.littletonrobotics.frc2026.util.FullSubsystem;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.lib.util.Util;
import frc.robot.subsystems.armMotor.ArmMotor;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConstants;
import frc.robot.subsystems.flywheelMotor.FlywheelMotor;

/**
 * Connects the mechanisms to the buttons. ControlBoard and the autos only use the commands in this
 * file, never a mechanism directly.
 */
public class Superstructure extends FullSubsystem {
	public static final Superstructure mInstance = new Superstructure();

	private boolean aimRequested = false;
	private boolean aimed = false;

	/** Heading that points the shooter (the back of the robot) at the target. */
	private final Supplier<Rotation2d> shotHeading =
			() -> ShootCalculator.getInstance().getParameters().turretAngle().plus(Rotation2d.k180deg);

	private Superstructure() {}

	// ------------------------------------------------------------------------------------------------
	// Mechanisms. Each command works while it runs. When it ends, the flywheel coasts to a stop and the
	// arm goes back to its retracted angle and holds there.
	// ------------------------------------------------------------------------------------------------

	public Command flywheelCommand() {
		return FlywheelMotor.mInstance.runCommand().withName("Superstructure/Flywheel");
	}

	public Command armCommand() {
		return ArmMotor.mInstance.deployCommand().withName("Superstructure/Arm");
	}

	public Command flywheelAndArmCommand() {
		return flywheelCommand().alongWith(armCommand()).withName("Superstructure/Flywheel + Arm");
	}

	// ------------------------------------------------------------------------------------------------
	// Auto-align with shoot on the move (SOTM)
	// ------------------------------------------------------------------------------------------------

	/**
	 * Turns the robot to the shot heading while it runs. The driver keeps driving, slower, and
	 * ShootCalculator corrects the heading for the robot's speed. It doesn't require any subsystem, so
	 * it can run together with the mechanism commands. To bind it in ControlBoard:
	 *
	 * <pre>{@code
	 * driver.leftTrigger(0.25).whileTrue(Superstructure.mInstance.aimCommand());
	 * }</pre>
	 *
	 * It works through Drive's default command, so it does nothing while a path is being followed.
	 *
	 * <p>It aims at the 2026 hub, or at a pass target once the robot is past the hub. For a new game, change
	 * the targets, the time of flight and the shot tables in LaunchCalculator. The flywheel speed and hood
	 * angle for the same shot come from LaunchCalculator.getInstance().getParameters().
	 */
	public Command aimCommand() {
		return Commands.startEnd(() -> aimRequested = true, () -> aimRequested = false)
				.withName("Superstructure/Aim");
	}

	/** True when the robot is pointing at the shot heading. Check it before you feed a shot. */
	public boolean isAimed() {
		return aimed;
	}

	/** Runs every loop after the CommandScheduler, so it already sees this loop's button presses. */
	@Override
	public void periodicAfterScheduler() {
		// Drive's default command reads these: it turns the robot to the shot heading and slows the driver down
		DriveConstants.supplierDirection = shotHeading;
		DriveConstants.pointToPointActive = aimRequested;

		aimed = Util.epsilonEquals(
				Drive.mInstance.getHeading(), shotHeading.get(), SuperstructureConstants.kAimTolerance);

		SmartDashboard.putBoolean("Superstructure/Aim Requested", aimRequested);
		SmartDashboard.putBoolean("Superstructure/Ready/Aimed", aimed);
	}
}
