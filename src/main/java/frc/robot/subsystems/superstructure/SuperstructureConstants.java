package frc.robot.subsystems.superstructure;

import static edu.wpi.first.units.Units.Degrees;

import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.units.measure.Angle;

public class SuperstructureConstants {
	/** The robot counts as aimed when its heading is this close to the shot heading. */
	public static final Angle kAimTolerance = Degrees.of(6.0);

	/**
	 * Where the shooter is on the robot, for the heading in ShootCalculator. When you move the shooter,
	 * change LauncherConstants.robotToLauncher too: the shot distance and the turning point use that one.
	 */
	public static final Transform3d kRobotToTurret = new Transform3d(0, 0.0, 0.44, Rotation3d.kZero);

	/** Seconds per robot loop. */
	public static final double kLoopPeriodSecs = 0.02;
}
