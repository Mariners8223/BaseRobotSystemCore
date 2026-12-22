package frc.robot.subsystems.TestForPidAndFF;

import frc.util.MarinersController.MarinersTalonFX;
import edu.wpi.first.units.measure.Voltage;
import frc.util.MarinersController.MarinersController.ControlMode;

public class testIOReal implements testIO {
    private final MarinersTalonFX leadMotor;
    private final MarinersTalonFX followerMotor;

    public testIOReal() {
        leadMotor = new MarinersTalonFX("Shooter/Lead flywheel Motor", testConstants.CONTROLLER_LOCATION,
                testConstants.LEAD_MOTOR_ID, testConstants.PIDF_GAINS);
        leadMotor.setCurrentLimits(40,30 );

        followerMotor = new MarinersTalonFX("Shooter/Follow flywheel Motor", testConstants.CONTROLLER_LOCATION,
                testConstants.FOLLOWER_MOTOR_ID);
        followerMotor.setCurrentLimits(40, 30);
        followerMotor.setMotorAsFollower(leadMotor, true);
    }
    public void setVoltage(Voltage voltage) {
        leadMotor.setVoltage(voltage);
    }
    public void setReference(double RPM) {
        leadMotor.setReference(3000, ControlMode.ProfiledVelocity);
    }
    public void update(testIOinputs inputs) {
        inputs.velocity = leadMotor.getVelocity();
        inputs.position = leadMotor.getPosition();
    }
}
