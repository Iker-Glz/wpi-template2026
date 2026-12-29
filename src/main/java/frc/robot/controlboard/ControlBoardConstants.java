package frc.robot.controlboard;

import edu.wpi.first.wpilibj2.command.button.CommandXboxController;

public class ControlBoardConstants {
	public static final CommandXboxController mDriverController = new CommandXboxController(0);
	public static final CommandXboxController mOperatorController = new CommandXboxController(1);

	public static final double[] timesOfRumble = {10, 35, 60, 85, 110, 130};

	public static final double stickDeadband = 0.07	;

	public static final double headingMauMultiplier = 7.5;
}

