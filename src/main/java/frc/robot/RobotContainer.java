package frc.robot;

import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.button.CommandPS5Controller;
import frc.robot.commands.Drive.DriveCommand;
import frc.robot.subsystems.DriveTrain.DriveBase;
import frc.robot.subsystems.TestForPidAndFF.testCommand;
import frc.robot.subsystems.TestForPidAndFF.testSub;
import frc.robot.subsystems.TestForPidAndFF.testSysid;
import frc.robot.subsystems.kicker.KickerOn;
import frc.robot.subsystems.kicker.KickerSubsystem;
import frc.robot.subsystems.transfer.TransferOn;
import frc.robot.subsystems.transfer.TransferSubsystem;

/** Creates the subsystems and connects the controller buttons to commands. */
public class RobotContainer {
    private final CommandPS5Controller driveController = new CommandPS5Controller(0);

    private final DriveBase driveBase = new DriveBase();
    private final testSub test = new testSub();
    private final testSysid sysid = new testSysid(test);
    private final KickerSubsystem kicker = new KickerSubsystem();
    private final TransferSubsystem transfer = new TransferSubsystem();

    public RobotContainer() {
        configureBindings();
    }

    private void configureBindings() {
        // left stick moves, right stick turns, R2 slows down
        driveBase.setDefaultCommand(new DriveCommand(driveBase, driveController));

        // press while the robot faces away from the driver
        driveController.options().onTrue(driveBase.resetOnlyDirection());

        // the motion magic test flywheel (1000 RPM), and feeding it with the kicker and the transfer
        driveController.L1().whileTrue(new testCommand(test, 1000));
        driveController.R1().whileTrue(new ParallelCommandGroup(new KickerOn(kicker), new TransferOn(transfer)));
        driveController.triangle().whileTrue(new SequentialCommandGroup(
            sysid.getForwardRoutineDynamic(),
            sysid.getReverseRoutinequasistatic(),
            sysid.getForwardsRoutinequasistatic(),
            sysid.getReverseRoutineDynamic()
        ));
    }

    public DriveBase getDriveBase() {
        return driveBase;
    }
}
