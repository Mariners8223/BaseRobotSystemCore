package frc.robot.subsystems.TestForPidAndFF;

import org.wpilib.units.measure.Voltage;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.framework.RobotBase;
import frc.robot.subsystems.TestForPidAndFF.testIO.testIOinputs;

public class testSub extends SubsystemBase{
    testIOinputsAutoLogged inputs = new testIOinputsAutoLogged();
    private final testIO io;
    public testSub() {
        io = RobotBase.isReal() ? new testIOReal() : new testIO() {};
    }
    public void setRPM(double RPM) {
        io.setReference(RPM);
    }
    public void stop() {
        io.stop();
    }
    public void setVoltage(Voltage voltage) {
        io.setVoltage(voltage);
    }
    
}
