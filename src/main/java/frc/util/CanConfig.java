package frc.util;

import com.ctre.phoenix6.CANBus;
import org.wpilib.hardware.bus.CANPort;

/**
 * Systemcore has several CAN ports (CAN_S0 to CAN_S4), so every CAN device needs to be told which port it is wired to.
 * Splitting the devices between ports lowers the traffic on each one.
 */
public final class CanConfig {
    /**
     * the port used by every device that isn't given a port of its own
     */
    public static final CANPort DEFAULT_PORT = CANPort.CAN_S0;

    private CanConfig() {}

    /**
     * @param port the port the device is wired to
     * @return the same port as a CANBus, for CTRE devices
     */
    public static CANBus ctreBus(CANPort port) {
        return new CANBus(port);
    }
}
