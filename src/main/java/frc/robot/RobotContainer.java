package frc.robot;

import com.ctre.phoenix6.SignalLogger;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandPS5Controller;
import frc.robot.subsystems.TestForPidAndFF.testCommand;
import frc.robot.subsystems.TestForPidAndFF.testSub;
import frc.robot.subsystems.TestForPidAndFF.testSysid;

public class RobotContainer {
    private final testSub test;
    private final testSysid sysid;
    public static CommandPS5Controller driveController;

    public RobotContainer() {
        test = new testSub();
        sysid = new testSysid(test);
        driveController = new CommandPS5Controller(0);

        configureBindings();
    }

    private void configureBindings() {
        driveController.L1().whileTrue(new testCommand(test, 3000));
        driveController.triangle().whileTrue(sysid.getForwardRoutineDynamic());
        driveController.cross().whileTrue(sysid.getForwardsRoutinequasistatic());

        driveController.circle().whileTrue(sysid.getForwardRoutineDynamic());
        driveController.square().whileTrue(sysid.getReverseRoutineDynamic());
    }

}