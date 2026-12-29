package frc.robot;

import com.ctre.phoenix6.SignalLogger;

import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SequentialCommandGroup;
import org.wpilib.command2.button.CommandDualSenseController;
import frc.robot.subsystems.TestForPidAndFF.testCommand;
import frc.robot.subsystems.TestForPidAndFF.testSub;
import frc.robot.subsystems.TestForPidAndFF.testSysid;

public class RobotContainer {
    
    private final testSub test;
    private final testSysid sysid;
    public static CommandDualSenseController driveController;

    public RobotContainer() {
        test = new testSub();
        sysid = new testSysid(test);
        driveController = new CommandDualSenseController(0);

        configureBindings();
    }

    private void configureBindings() {

        driveController.L1().whileTrue(new testCommand(test, 3000));
        driveController.triangle().whileTrue(new SequentialCommandGroup(
            sysid.getForwardRoutineDynamic(),
            sysid.getReverseRoutinequasistatic(),
            sysid.getForwardsRoutinequasistatic(),
            sysid.getReverseRoutineDynamic()
        ));
    }

}