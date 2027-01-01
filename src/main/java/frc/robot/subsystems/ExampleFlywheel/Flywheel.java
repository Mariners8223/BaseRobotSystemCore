package frc.robot.subsystems.ExampleFlywheel;

import static frc.robot.Constants.ROBOT_TYPE;

import frc.robot.Constants.RobotType;
import org.littletonrobotics.junction.Logger;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.units.Units;

/**
 * An example to copy when adding a mechanism. It isn't connected to the robot.
 * See docs/guides/add-a-subsystem.md
 *
 * <p>The subsystem only knows {@link FlywheelIO}, so the same code runs with real motors, simulated motors or a log.
 */
public class Flywheel extends SubsystemBase {
    private final FlywheelIO io;
    private final FlywheelInputsAutoLogged inputs = new FlywheelInputsAutoLogged();
    private final SysIdRoutine sysId;

    /** the speed we want, in rotations per second. 0 when stopped */
    private double targetVelocity = 0;

    public Flywheel() {
        if (RobotBase.isReal()) io = new FlywheelIOReal();
        else if (ROBOT_TYPE == RobotType.REPLAY) io = new FlywheelIO() {};
        else io = new FlywheelIOSim();

        sysId = new SysIdRoutine(
                new SysIdRoutine.Config(null, null, null,
                        state -> Logger.recordOutput("SysIDStates/Flywheel", state.toString())),
                new SysIdRoutine.Mechanism(voltage -> io.setVoltage(voltage.in(Units.Volts)),
                        null, // AdvantageKit already logs the motor
                        this));
    }

    @Override
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs(getName(), inputs);

        Logger.recordOutput(getName() + "/Target Velocity", targetVelocity);
    }

    /**
     * Spins until the command is interrupted, and then stops.
     * Use it with whileTrue, or with a deadline in autonomous.
     *
     * @param velocity in rotations per second
     */
    public Command spinAt(double velocity) {
        return runEnd(() -> setVelocity(velocity), this::stop).withName("Spin At " + velocity);
    }

    public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
        return sysId.quasistatic(direction);
    }

    public Command sysIdDynamic(SysIdRoutine.Direction direction) {
        return sysId.dynamic(direction);
    }

    /** @return true when the flywheel spins at the speed we want */
    public boolean isReady() {
        return targetVelocity != 0
                && Math.abs(inputs.velocity - targetVelocity) < FlywheelConstants.VELOCITY_TOLERANCE;
    }

    /** @return the measured speed in rotations per second */
    public double getVelocity() {
        return inputs.velocity;
    }

    private void setVelocity(double velocity) {
        targetVelocity = velocity;
        io.setVelocity(velocity);
    }

    private void stop() {
        targetVelocity = 0;
        io.stop();
    }
}
