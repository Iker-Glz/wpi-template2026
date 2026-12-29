package frc.robot;

/**
 Gracias ricky me daba hueva checar todos los puertos
 */
public enum Ports {

	ARM_CANCODER(14, "6647_Mechanisms"),
	ARM_MOTOR(15, "6647_Mechanisms"),

	FLYWHEEL_MOTOR(20, "6647_Mechanisms"),
	FLYWHEEL_FOLLOWER(21, "6647_Mechanisms"),

	CANDLE(-29, "6647_Mechanisms");

	/**
	 * CanStatus uses this name. It checks this port as a CANcoder and every other one as a TalonFX, so if you
	 * add another CANcoder, add it to that check too.
	 */
	public static final Ports INTAKE_CANCODER = ARM_CANCODER;

	public final int id;
	public final String bus;

	private Ports(int id, String bus) {
		this.id = id;
		this.bus = bus;
	}
}
