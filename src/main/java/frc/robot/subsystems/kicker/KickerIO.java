package frc.robot.subsystems.kicker;

import org.littletonrobotics.junction.AutoLog;

/**
 * Hardware layer of the kicker (pushes the balls into the flywheel).
 * The methods do nothing by default, so {@code new KickerIO() {}} is used in simulation and replay.
 */
public interface KickerIO {
    /** Logged under "Shooter/Kicker". */
    @AutoLog
    class KickerIOInputs {
        double currentRPM;
    }

    /**
     * Runs the kicker in closed-loop velocity.
     *
     * @param setpointRps the target speed (rotations per second)
     * @param ffVolts     the feedforward to add (volts)
     */
    default void setRPS(double setpointRps, double ffVolts) {}

    /**
     * Runs the kicker open loop.
     *
     * @param dutyCycle the output, -1 to 1
     */
    default void setDutyCycle(double dutyCycle) {}

    /**
     * Reads the sensors.
     *
     * @param inputs the inputs to fill
     */
    default void update(KickerIOInputs inputs) {}
}
