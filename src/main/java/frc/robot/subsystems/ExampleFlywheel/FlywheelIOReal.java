package frc.robot.subsystems.ExampleFlywheel;

import static frc.robot.subsystems.ExampleFlywheel.FlywheelConstants.*;

import frc.util.MarinersController.MarinersController.ControlMode;
import frc.util.MarinersController.MarinersTalonFX;

class FlywheelIOReal implements FlywheelIO {
    private final MarinersTalonFX leadMotor =
            new MarinersTalonFX("Flywheel/Lead Motor", CONTROLLER_LOCATION, LEAD_MOTOR_ID, GAINS);
    private final MarinersTalonFX followerMotor =
            new MarinersTalonFX("Flywheel/Follower Motor", CONTROLLER_LOCATION, FOLLOWER_MOTOR_ID);

    FlywheelIOReal() {
        leadMotor.setProfile(PROFILE);
        leadMotor.setCurrentLimits(CURRENT_LIMIT, CURRENT_THRESHOLD);

        followerMotor.setCurrentLimits(CURRENT_LIMIT, CURRENT_THRESHOLD);
        followerMotor.setMotorAsFollower(leadMotor, true);
    }

    @Override
    public void updateInputs(FlywheelInputs inputs) {
        inputs.velocity = leadMotor.getVelocity();
        inputs.position = leadMotor.getPosition();
    }

    @Override
    public void setVelocity(double velocity) {
        leadMotor.setReference(velocity, ControlMode.ProfiledVelocity);
    }

    @Override
    public void setVoltage(double volts) {
        leadMotor.setVoltage(volts);
    }

    @Override
    public void stop() {
        leadMotor.stopMotor();
    }
}
