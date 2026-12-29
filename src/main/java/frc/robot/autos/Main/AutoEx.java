package frc.robot.autos.Main;

import choreo.auto.AutoFactory;
import choreo.auto.AutoTrajectory;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj2.command.ParallelDeadlineGroup;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.robot.autos.Utils.AutoHelpers;
import frc.robot.autos.Utils.AutoModeBase;
import frc.robot.subsystems.superstructure.Superstructure;

public final class AutoEx extends AutoModeBase {

    public AutoEx(AutoFactory factory) {
        super(factory, "autoEx");

        AutoTrajectory path = trajectory("autoEx");
		AutoTrajectory path2 = trajectory("autoEx2");
		Pose2d startPose = path.getInitialPose().get();

		// Event markers from Choreo: these run while the robot follows the path
		path.atTime("intake").onTrue(Superstructure.mInstance.armCommand());
		path.atTime("shoot").onTrue(Superstructure.mInstance.flywheelCommand());
		path2.atTime("intake").onTrue(Superstructure.mInstance.armCommand());
		path2.atTime("shoot").onTrue(Superstructure.mInstance.flywheelCommand());

		// asProxy() lets the sequence and the event markers use the same mechanisms without cancelling the auto
        prepRoutine(
			AutoHelpers.resetPoseIfWithoutEstimate(startPose),
			cmdWithAccuracy(path),
			new ParallelDeadlineGroup(new WaitCommand(3.5), Superstructure.mInstance.flywheelAndArmCommand()).asProxy(),
			cmdWithAccuracy(path2),
			new ParallelDeadlineGroup(new WaitCommand(3.5), Superstructure.mInstance.flywheelAndArmCommand()).asProxy()
		);
    }
}
