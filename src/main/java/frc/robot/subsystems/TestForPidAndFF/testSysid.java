package frc.robot.subsystems.TestForPidAndFF;

import org.wpilib.command2.Command;
import org.wpilib.command2.sysid.SysIdRoutine;
import org.wpilib.command2.sysid.SysIdRoutine.Direction;
import org.littletonrobotics.junction.Logger;

public class testSysid {
    private final SysIdRoutine testRoutine;

    private SysIdRoutine.Direction currentDirection = SysIdRoutine.Direction.FORWARD;


    public testSysid(testSub test) {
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
        return testRoutine.dynamic(Direction.FORWARD);
    }
    public Command getReverseRoutineDynamic() {
        return testRoutine.dynamic(Direction.REVERSE);
    }
    public Command getForwardsRoutinequasistatic() {
        return testRoutine.quasistatic(Direction.FORWARD);
    }
    public Command getReverseRoutinequasistatic() {
        return testRoutine.quasistatic(Direction.REVERSE);
    }

}
