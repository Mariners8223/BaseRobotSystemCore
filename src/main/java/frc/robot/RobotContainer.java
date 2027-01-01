package frc.robot;

import org.wpilib.command2.button.CommandDualSenseController;
import frc.robot.commands.Drive.DriveCommand;
import frc.robot.subsystems.DriveTrain.DriveBase;

/** Creates the subsystems and connects the controller buttons to commands. */
public class RobotContainer {
    private final CommandDualSenseController driveController = new CommandDualSenseController(0);

    private final DriveBase driveBase = new DriveBase();

    public RobotContainer() {
        configureBindings();
    }

    private void configureBindings() {
        // left stick moves, right stick turns, R2 slows down
        driveBase.setDefaultCommand(new DriveCommand(driveBase, driveController));

        // press while the robot faces away from the driver
        driveController.options().onTrue(driveBase.resetOnlyDirection());
    }

    public DriveBase getDriveBase() {
        return driveBase;
    }
}
