package frc.robot.subsystems.transfer;

/**
 * Hardware layer of the transfer and funnel. Nothing is logged here (the motors log themselves).
 * The methods do nothing by default, so {@code new TransferIO() {}} is used in simulation and replay.
 */
public interface TransferIO {
    /**
     * Runs the transfer and the funnel open loop.
     *
     * @param dutyCycle the output, -1 to 1 (positive = toward the shooter)
     */
    default void setDutyCycle(double dutyCycle) {}
}
