package frc.robot.subsystems.TestForPidAndFF;

import org.littletonrobotics.junction.AutoLog;

import edu.wpi.first.units.measure.Voltage;

public interface testIO {
    @AutoLog
    static class testIOinputs {
        public double velocity;
        public double position;
    }
    public void update(testIOinputs inputs);
    public void setReference(double RPM);
    public void setVoltage(Voltage voltage);
    public void stop();
}
