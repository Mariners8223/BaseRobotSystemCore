package frc.robot.subsystems.TestForPidAndFF;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;

import org.littletonrobotics.junction.Logger;

import frc.util.MarinersController.MarinersTalonFX;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.units.measure.Voltage;
import frc.util.MarinersController.MarinersController.ControlMode;

public class testIOReal implements testIO {
    private final MarinersTalonFX leadMotor;
    // private final MarinersTalonFX followerMotor;
    private final MotionMagicVelocityVoltage velocityRequest = new MotionMagicVelocityVoltage(0);

    public testIOReal() {
        leadMotor = new MarinersTalonFX("Shooter/Lead flywheel Motor", testConstants.CONTROLLER_LOCATION,
                testConstants.LEAD_MOTOR_ID, testConstants.PIDF_GAINS);
        leadMotor.setMotorInverted(true);
        leadMotor.setCurrentLimits(80,60 );
        configureMotionMagic();

        // followerMotor = new MarinersTalonFX("Shooter/Follow flywheel Motor", testConstants.CONTROLLER_LOCATION,
        //         testConstants.FOLLOWER_MOTOR_ID);
        // followerMotor.setCurrentLimits(80, 60);P
        // followerMotor.setMotorAsFollower(leadMotor, true);
    }

    private void configureMotionMagic() {
        Slot0Configs gains = new Slot0Configs()
                .withKS(testConstants.ks)
                .withKV(testConstants.kv)
                .withKA(testConstants.ka)
                .withKP(testConstants.kp)
                .withKI(testConstants.ki)
                .withKD(testConstants.kd);

        MotionMagicConfigs ramp = new MotionMagicConfigs()
                .withMotionMagicAcceleration(testConstants.MOTION_MAGIC_ACCELERATION)
                .withMotionMagicJerk(testConstants.MOTION_MAGIC_JERK);

        checkStatus("gains", leadMotor.getMotor().getConfigurator().apply(gains));
        checkStatus("ramp limits", leadMotor.getMotor().getConfigurator().apply(ramp));
    }

    private void checkStatus(String what, StatusCode status) {
        if (!status.isOK()) {
            DriverStation.reportError("Error setting flywheel Motion Magic " + what + ": " + status.getName(), false);
        }
    }

    public void setVoltage(Voltage voltage) {
        leadMotor.setVoltage(voltage);
    }
    public void setReference(double RPM) {
        if (leadMotor.getControlMode() != ControlMode.Stopped) {
            leadMotor.stopMotor();
        }
        double targetRps = RPM / 60.0;
        leadMotor.getMotor().setControl(velocityRequest.withVelocity(targetRps));
        Logger.recordOutput("Flywheel/TargetRPS", targetRps);
    }
    public void stop() {
        leadMotor.stopMotor();
        Logger.recordOutput("Flywheel/TargetRPS", 0.0);
    }
    public void update(testIOinputs inputs) {
        inputs.velocity = leadMotor.getVelocity();
        inputs.position = leadMotor.getPosition();
    }
}
