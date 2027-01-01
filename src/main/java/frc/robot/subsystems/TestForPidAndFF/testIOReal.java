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
                testConstants.LEAD_MOTOR_ID);
        leadMotor.setMotorInverted(true);
        leadMotor.setCurrentLimits(80,60 );
        leadMotor.setMotionMagic(testConstants.PIDF_GAINS);

        // followerMotor = new MarinersTalonFX("Shooter/Follow flywheel Motor", testConstants.CONTROLLER_LOCATION,
        //         testConstants.FOLLOWER_MOTOR_ID);
        // followerMotor.setCurrentLimits(80, 60);P
        // followerMotor.setMotorAsFollower(leadMotor, true);
    }

    public void setVoltage(Voltage voltage) {
        leadMotor.setVoltage(voltage);
    }
    public void setReference(double RPM) {
        leadMotor.setReference(RPM/60, ControlMode.ProfiledVelocity);

        Logger.recordOutput("Flywheel/TargetRPS", RPM/60);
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
