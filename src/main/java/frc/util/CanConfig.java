package frc.util;

import com.ctre.phoenix6.CANBus;

/**
 * The CAN bus that CTRE devices are wired to. REV devices always use the CAN bus of the roboRIO.
 */
public final class CanConfig {
    /**
     * the bus used by every CTRE device that isn't given a bus of its own.
     * For a CANivore, use {@code new CANBus("name")} with its name from Phoenix Tuner
     */
    public static final CANBus DEFAULT_BUS = CANBus.roboRIO();

    private CanConfig() {}
}
