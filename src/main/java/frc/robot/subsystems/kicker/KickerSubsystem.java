package frc.robot.subsystems.kicker;

import org.littletonrobotics.junction.Logger;

import org.wpilib.command2.SubsystemBase;
import org.wpilib.framework.RobotBase;

/** The kicker: pushes the balls from the transfer into the flywheel. */
public class KickerSubsystem extends SubsystemBase {
    private final KickerIO io;
    private final KickerIOInputsAutoLogged inputs = new KickerIOInputsAutoLogged();

    /** Creates the kicker, with the real hardware only on the real robot. */
    public KickerSubsystem() {
        io = RobotBase.isReal() ? new KickerIOReal() : new KickerIO() {};
    }

    /**
     * Runs the kicker open loop.
     *
     * @param dutyCycle the output, -1 to 1
     */
    public void setDutyCycle(double dutyCycle) {
        io.setDutyCycle(dutyCycle);
    }

    /** Stops the kicker (0 output, so both motors coast). */
    public void stop() {
        io.setDutyCycle(0);
    }

    /** Reads and logs the inputs. */
    @Override
    public void periodic() {
        io.update(inputs);
    }
}
