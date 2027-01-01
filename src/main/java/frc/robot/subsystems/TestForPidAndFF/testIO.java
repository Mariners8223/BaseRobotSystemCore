package frc.robot.subsystems.TestForPidAndFF;

import org.littletonrobotics.junction.AutoLog;

import edu.wpi.first.units.measure.Voltage;

/** The methods do nothing by default, so {@code new testIO() {}} is used in simulation and replay. */
public interface testIO {
    @AutoLog
    static class testIOinputs {
        public double velocity;
        public double position;
    }
    default void update(testIOinputs inputs) {}
    default void setReference(double RPM) {}
    default void setVoltage(Voltage voltage) {}
    default void stop() {}
}
