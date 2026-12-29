package frc.robot.autos.Secondary;

import choreo.auto.AutoFactory;
import choreo.auto.AutoTrajectory;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj2.command.ParallelDeadlineGroup;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.robot.autos.Utils.AutoHelpers;
import frc.robot.autos.Utils.AutoModeBase;
import frc.robot.subsystems.superstructure.Superstructure;

public final class test extends AutoModeBase {

    public test(AutoFactory factory) {
        super(factory, "test");

        AutoTrajectory path = trajectory("NewPath");
		Pose2d startPose = path.getInitialPose().get();

        prepRoutine(
			AutoHelpers.resetPoseIfWithoutEstimate(startPose),
			cmdWithAccuracy(path),
			new ParallelDeadlineGroup(new WaitCommand(2.0), Superstructure.mInstance.flywheelCommand()).asProxy(),
			new ParallelDeadlineGroup(new WaitCommand(2.0), Superstructure.mInstance.armCommand()).asProxy()
		);
    }
}
