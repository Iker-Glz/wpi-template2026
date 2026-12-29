package frc.robot;

import choreo.auto.AutoFactory;
import edu.wpi.first.wpilibj.DriverStation;

public class RobotConstants {
	public static String kSerial;
	public static boolean isComp;
	public static boolean isOmega;
	boolean vida = false;

	static {
		RobotConstants.isComp = false;
		RobotConstants.isOmega = true;
		RobotConstants.isRedAlliance = false;
	}
	public static boolean isRedAlliance(){
		return DriverStation.getAlliance()
		.map(alliance -> alliance == DriverStation.Alliance.Red)
		.orElse(false);
	}

	public static boolean isRedAlliance;
	public static AutoFactory mAutoFactory;

	public static final String kCompSerial = "03415A0E";
	public static final String kOmegaSerial = "032B4B47";

	/** The dashboard "battery good" light turns off below this voltage. */
	public static final double kBatteryGoodVoltage = 12.5;

	/** PDH channel currents are read once every this many loops (5 loops = 10 times a second). */
	public static final int kPdpLogEveryNLoops = 5;
}
