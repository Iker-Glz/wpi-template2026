package frc.robot.subsystems.canStatus;

import java.util.LinkedHashMap;
import java.util.Map;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Ports;
import frc.robot.subsystems.drive.TunerConstants;

public class CanStatus extends SubsystemBase {
	public static final CanStatus mInstance = new CanStatus();

	private static final int kUpdateEveryNLoops = 10; // ~5 Hz

	private final Map<String, ParentDevice> devices = new LinkedHashMap<>();
	private int loopCounter = 0;

	private CanStatus() {
		CANBus driveBus = TunerConstants.kCANBus;
		devices.put("Pigeon", new Pigeon2(13, driveBus));
		addModule("FL", 1, driveBus);
		addModule("FR", 4, driveBus);
		addModule("BL", 7, driveBus);
		addModule("BR", 10, driveBus);

		for (Ports port : Ports.values()) {
			if (port.id < 0) {
				continue;
			}
			CANBus bus = new CANBus(port.bus);
			if (port == Ports.INTAKE_CANCODER) {
				devices.put(port.name(), new CANcoder(port.id, bus));
			} else if (port != Ports.CANDLE) {
				devices.put(port.name(), new TalonFX(port.id, bus));
			}
		}
	}

	// for swerve ids 
	private void addModule(String name, int firstId, CANBus bus) {
		devices.put(name + " Drive", new TalonFX(firstId, bus));
		devices.put(name + " Steer", new TalonFX(firstId + 1, bus));
		devices.put(name + " Encoder", new CANcoder(firstId + 2, bus));
	}

	@Override
	public void periodic() {
		if (++loopCounter < kUpdateEveryNLoops) {
			return;
		}
		loopCounter = 0;

		boolean allOk = true;
		int numConnected = 0;
		for (Map.Entry<String, ParentDevice> entry : devices.entrySet()) {
			boolean connected = entry.getValue().isConnected();
			SmartDashboard.putBoolean("CAN/" + entry.getKey(), connected);
			if (connected) {
				numConnected++;
			} else {
				allOk = false;
			}
		}
		SmartDashboard.putBoolean("CAN/All OK", allOk);
		SmartDashboard.putString("CAN/Connected", numConnected + "/" + devices.size());
	}
}
