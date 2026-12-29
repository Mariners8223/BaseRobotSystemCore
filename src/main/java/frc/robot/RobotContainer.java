package frc.robot;

import com.ctre.phoenix6.SignalLogger;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.button.CommandPS5Controller;
import frc.robot.subsystems.transfer.TransferOn;
import frc.robot.subsystems.transfer.TransferSubsystem;
import frc.robot.subsystems.kicker.KickerSubsystem;
import frc.robot.subsystems.TestForPidAndFF.testCommand;
import frc.robot.subsystems.TestForPidAndFF.testSub;
import frc.robot.subsystems.TestForPidAndFF.testSysid;

public class RobotContainer {
    private final testSub test;
    private final testSysid sysid;
    private final KickerSubsystem kicker;
    private final TransferSubsystem transfer;
    public static CommandPS5Controller driveController;

    public RobotContainer() {
        test = new testSub();
        sysid = new testSysid(test);
        kicker = new KickerSubsystem();
        transfer = new TransferSubsystem();
        driveController = new CommandPS5Controller(0);

        configureBindings();
    }

    private void configureBindings() {

        driveController.L1().whileTrue(new testCommand(test, 1000));
        driveController.R1().whileTrue(new ParallelCommandGroup(new frc.robot.subsystems.kicker.KickerOn(kicker), new TransferOn(transfer)));
        driveController.triangle().whileTrue(new SequentialCommandGroup(
            sysid.getForwardRoutineDynamic(),
            sysid.getReverseRoutinequasistatic(),
            sysid.getForwardsRoutinequasistatic(),
            sysid.getReverseRoutineDynamic()
        ));
    }

}