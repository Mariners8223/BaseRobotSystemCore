package frc.robot.subsystems.transfer;

import org.wpilib.command2.SubsystemBase;
import org.wpilib.framework.RobotBase;

/** The transfer and funnel: move balls from the intake to the kicker. Always run together. */
public class TransferSubsystem extends SubsystemBase {
    private final TransferIO io;

    /** Creates the transfer, with the real hardware only on the real robot. */
    public TransferSubsystem() {
        io = RobotBase.isReal() ? new TransferIOReal() : new TransferIO() {};
    }

    /**
     * Runs the transfer and the funnel open loop.
     *
     * @param dutyCycle the output, -1 to 1 (positive = toward the shooter)
     */
    public void setDutyCycle(double dutyCycle) {
        io.setDutyCycle(dutyCycle);
    }

    /** Stops both motors (they coast). */
    public void stop() {
        io.setDutyCycle(0);
    }
}
