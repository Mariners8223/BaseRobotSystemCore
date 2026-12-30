package frc.robot.subsystems.ExampleFlywheel;

import org.littletonrobotics.junction.AutoLog;

/**
 * Everything the flywheel needs from its hardware.
 * The methods do nothing by default, so {@code new FlywheelIO() {}} is the replay version.
 */
public interface FlywheelIO {
    /** what we measure. AdvantageKit saves it to the log, and replay reads it back from there */
    @AutoLog
    class FlywheelInputs {
        public double velocity = 0; // rotations per second
        public double position = 0; // rotations
    }

    default void updateInputs(FlywheelInputs inputs) {}

    /** @param velocity in rotations per second */
    default void setVelocity(double velocity) {}

    default void setVoltage(double volts) {}

    default void stop() {}
}
