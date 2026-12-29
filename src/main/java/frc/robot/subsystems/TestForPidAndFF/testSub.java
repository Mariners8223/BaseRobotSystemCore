package frc.robot.subsystems.TestForPidAndFF;

import org.wpilib.units.measure.Voltage;
import org.wpilib.command2.SubsystemBase;
import frc.robot.subsystems.TestForPidAndFF.testIO.testIOinputs;

public class testSub extends SubsystemBase{
    testIOinputsAutoLogged inputs = new testIOinputsAutoLogged();
    testIOReal io;
    public testSub() {
        io = new testIOReal();
    }
    public void setRPM(double RPM) {
        io.setReference(RPM);
    }
    public void setVoltage(Voltage voltage) {
        io.setVoltage(voltage);
    }
    
}
