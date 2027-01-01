package frc.util;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import org.wpilib.hardware.bus.CANPort;

/**
 * Systemcore has several CAN ports (CAN_S0 to CAN_S4), so every CAN device needs to be told which port it is wired to.
 * CTRE devices use CAN FD, which is faster, but a device that only knows CAN 2.0 can't share a bus with it.
 * That is why the two kinds of devices have separate ports, and using the wrong one throws an error.
 */
public final class CanConfig {
    /**
     * CAN FD, only for Phoenix 6 devices (TalonFX, CANcoder, Pigeon 2). Phoenix supports CAN FD only on CAN_S2
     */
    public static final CANPort CTRE_PORT = CANPort.CAN_S2;

    /**
     * CAN 2.0, for everything else: REV devices, power distribution and pneumatics (also the PDP and PCM of CTRE)
     */
    public static final CANPort CLASSIC_PORT = CANPort.CAN_S4;

    private CanConfig() {}

    /**
     * Turns on CAN FD on {@link #CTRE_PORT}. Every boot starts without it, so call this on every start of the robot code,
     * before any CAN device is created. The ctre-canfd package has to be installed on the Systemcore.
     *
     * @return OK if CAN FD is on
     */
    public static StatusCode enableCtreCanFd() {
        return CANBus.setSystemcoreCANSpeed(CTRE_PORT, CANBus.CANSpeed.CANFD_CTRE);
    }

    /**
     * @param port the port the device is wired to
     * @return the same port as a CANBus, for CTRE devices
     */
    public static CANBus ctreBus(CANPort port) {
        checkCtrePort(port);
        return new CANBus(port);
    }

    /**
     * @throws IllegalArgumentException if a CTRE device can't be on this port
     */
    public static void checkCtrePort(CANPort port) {
        if (port == CLASSIC_PORT)
            throw new IllegalArgumentException(port + " is for devices without CAN FD, CTRE devices belong on " + CTRE_PORT);
    }

    /**
     * @throws IllegalArgumentException if a device without CAN FD can't be on this port
     */
    public static void checkClassicPort(CANPort port) {
        if (port == CTRE_PORT)
            throw new IllegalArgumentException(port + " uses CAN FD and is only for CTRE devices, use " + CLASSIC_PORT);
    }
}
