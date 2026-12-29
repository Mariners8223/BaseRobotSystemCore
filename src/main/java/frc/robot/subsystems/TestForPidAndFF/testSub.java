package frc.robot.subsystems.TestForPidAndFF;

import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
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
    public void stop() {
        io.stop();
    }
    public void setVoltage(Voltage voltage) {
        io.setVoltage(voltage);
    }
    
}
