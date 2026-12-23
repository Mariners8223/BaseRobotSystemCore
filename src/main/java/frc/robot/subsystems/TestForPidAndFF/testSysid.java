package frc.robot.subsystems.TestForPidAndFF;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import org.littletonrobotics.junction.Logger;

public class testSysid {
    private final SysIdRoutine testRoutine;

    private SysIdRoutine.Direction currentDirection = SysIdRoutine.Direction.kForward;


    public testSysid(testSub test) {
        test = new testSub();
        testRoutine = new SysIdRoutine(
           new SysIdRoutine.Config(
            null,null,null, (state) -> Logger.recordOutput("SysIDStates/Test", state.toString())
           ),
                new SysIdRoutine.Mechanism(
                        test::setVoltage,
                        null, //should be null (use advantage kit)
                        test
                ));
    }
    public Command getForwardRoutineDynamic() {
        return testRoutine.dynamic(Direction.kForward);
    }
    public Command getReverseRoutineDynamic() {
        return testRoutine.dynamic(Direction.kReverse);
    }
    public Command getForwardsRoutinequasistatic() {
        return testRoutine.quasistatic(Direction.kForward);
    }
    public Command getReverseRoutinequasistatic() {
        return testRoutine.quasistatic(Direction.kReverse);
    }

}
