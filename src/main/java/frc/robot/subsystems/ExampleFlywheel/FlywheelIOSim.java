package frc.robot.subsystems.ExampleFlywheel;

import static frc.robot.subsystems.ExampleFlywheel.FlywheelConstants.*;

import frc.util.MarinersController.MarinersController.ControlMode;
import frc.util.MarinersController.MarinersSimMotor;
import edu.wpi.first.math.system.plant.DCMotor;

class FlywheelIOSim implements FlywheelIO {
    // the simulated motor needs kV and kA in radians
    private final MarinersSimMotor motor = new MarinersSimMotor("Flywheel/Sim Motor", DCMotor.getKrakenX60(2),
            KV / (2 * Math.PI), KA / (2 * Math.PI), 1, 1);

    FlywheelIOSim() {
        motor.setPIDF(GAINS);
        motor.setProfile(PROFILE);
    }

    @Override
    public void updateInputs(FlywheelInputs inputs) {
        inputs.velocity = motor.getVelocity();
        inputs.position = motor.getPosition();
    }

    @Override
    public void setVelocity(double velocity) {
        motor.setReference(velocity, ControlMode.ProfiledVelocity);
    }

    @Override
    public void setVoltage(double volts) {
        motor.setVoltage(volts);
    }

    @Override
    public void stop() {
        motor.stopMotor();
    }
}
