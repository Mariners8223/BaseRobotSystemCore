package frc.robot.subsystems.DriveTrain.SwerveModules;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.units.measure.Voltage;
import org.wpilib.framework.RobotBase;
import frc.robot.Constants;

import org.littletonrobotics.junction.Logger;

import static frc.robot.Constants.ROBOT_TYPE;

public class SwerveModule {

    /**
     * the name of the swerve modules by order
     */
    public enum ModuleName {
        Front_Left,
        Front_Right,
        Back_Left,
        Back_Right
    }

    private final String moduleName;
    private final SwerveModuleIO io;
    private final SwerveModuleIOInputsAutoLogged inputs = new SwerveModuleIOInputsAutoLogged();

    public SwerveModule(ModuleName name) {
        this.moduleName = name.toString();

        if (RobotBase.isReal()) {
            io = new SwerveModuleIODevBot(name);
        } else {
            io = ROBOT_TYPE == Constants.RobotType.REPLAY ? new SwerveModuleIOSIM.SwerveModuleIOReplay() : new SwerveModuleIOSIM(name);

        }
    }

    public SwerveModulePosition modulePeriodic() {
        io.updateInputs(inputs);

        Logger.processInputs("SwerveModule/" + moduleName, inputs);

        return new SwerveModulePosition(inputs.drivePositionMeters, inputs.currentState.angle);
    }

    public SwerveModuleVelocity run(SwerveModuleVelocity targetState) {
        targetState = targetState.optimize(inputs.currentState.angle).cosineScale(inputs.currentState.angle);

        io.setDriveMotorReference(targetState.velocity);
        io.setSteerMotorReference(targetState.angle.getRotations());

        return targetState;
    }

    public SwerveModuleVelocity run(SwerveModuleVelocity targetState, double acceleration) {
        double inputtedVelocity = targetState.velocity;

        targetState = targetState.optimize(inputs.currentState.angle);

        //checks if the speed was flipped
        if(Math.signum(inputtedVelocity) != Math.signum(targetState.velocity)){
            acceleration = -acceleration;
        }

        double cosineValue = targetState.angle.minus(inputs.currentState.angle).getCos();

        targetState.velocity *= cosineValue;
        acceleration *= cosineValue;

        io.setDriveMotorReference(targetState.velocity, acceleration);
        io.setSteerMotorReference(targetState.angle.getRotations());

        return targetState;
    }

    public void runSysID(double voltage, Rotation2d angle) {
        io.setDriveMotorVoltage(voltage);
        io.setSteerMotorReference(angle.getRotations());
    }

    public void runSysIDSteer(Voltage voltage){
        io.setDriveMotorVoltage(0);
        io.setSteerMotorVoltage(voltage.baseUnitMagnitude());
    }

    public SwerveModuleVelocity getCurrentState() {
        return inputs.currentState;
    }

    public void runDriveCalibration() {
        io.startDriveCalibration();
    }

    public void stopDriveCalibration() {
        io.endDriveCalibration();
    }

    public void runSteerCalibration() {
        io.startSteerCalibration();
    }

    public void stopSteerCalibration() {
        io.endSteerCalibration();
    }

    public void setIdleMode(boolean isBrakeMode) {
        io.setIdleMode(isBrakeMode);
    }

    public void resetDriveEncoder() {
        io.resetDriveEncoder();
    }
}
