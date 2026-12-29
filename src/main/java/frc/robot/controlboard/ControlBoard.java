package frc.robot.controlboard;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.rumble.MatchTime;
import frc.robot.subsystems.rumble.Rumble;
import frc.robot.subsystems.superstructure.Superstructure;

public class ControlBoard extends SubsystemBase {
	public static final ControlBoard mInstance = new ControlBoard();

	private CommandXboxController driver = ControlBoardConstants.mDriverController;
	private CommandXboxController operator = ControlBoardConstants.mOperatorController;

	private final Rumble driverRumble = new Rumble(driver.getHID());
	private final Rumble operatorRumble = new Rumble(operator.getHID());

	public void configureBindings() {
		// resetear el heading del field centric
		driver.back()
				.onTrue(Commands.runOnce(
						() -> {
							Drive.mInstance.getGeneratedDrive().seedFieldCentric(Rotation2d.k180deg);
						}, Drive.mInstance)
						.ignoringDisable(true));

		driverControls();

		for(double sec : ControlBoardConstants.timesOfRumble){
			MatchTime.teleopRemaining(sec)
    		.onTrue(driverRumble.pulse(5, 1.0, Units.Seconds.of(0.5), Units.Seconds.of(0.15))
			.alongWith(operatorRumble.pulse(5, 1.0, Units.Seconds.of(0.5), Units.Seconds.of(0.15))));
		}
	}

	public void driverControls() {
		// flywheel
		driver.a()
			.whileTrue(Superstructure.mInstance.flywheelCommand());

		// arm
		driver.b()
			.whileTrue(Superstructure.mInstance.armCommand());

		// flywheel y arm juntos
		driver.x()
			.whileTrue(Superstructure.mInstance.flywheelAndArmCommand());
	}

	public boolean untouchedJoystick() {
		return Math.abs(driver.getLeftX()) < ControlBoardConstants.stickDeadband && Math.abs(driver.getLeftY()) < ControlBoardConstants.stickDeadband
				&& Math.abs(driver.getRightX()) < ControlBoardConstants.stickDeadband && Math.abs(driver.getRightY()) < ControlBoardConstants.stickDeadband;
	}

}
