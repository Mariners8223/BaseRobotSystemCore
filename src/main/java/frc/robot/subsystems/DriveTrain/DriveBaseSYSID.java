package frc.robot.subsystems.DriveTrain;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.units.Units;
import org.wpilib.command2.Command;
import org.wpilib.command2.button.CommandGenericHID;
import org.wpilib.command2.sysid.SysIdRoutine;
import org.littletonrobotics.junction.Logger;

import java.util.function.Supplier;

public class DriveBaseSYSID {
    private final SysIdRoutine steerMotorsRoutine;
    private final SysIdRoutine driveMotorsRoutine;

    private final SysIdRoutine ThetaRoutine;

    private SysIdRoutine.Direction currentDirection = SysIdRoutine.Direction.FORWARD;

    public DriveBaseSYSID(DriveBase driveBase, CommandGenericHID controller) {


        Supplier<Rotation2d>
        controllerAngle = () -> {
            Rotation2d angle = new Rotation2d(-controller.getRawAxis(1), -controller.getRawAxis(0));

            if(currentDirection == SysIdRoutine.Direction.REVERSE) return angle.plus(Rotation2d.PI);
            return angle;
        };


        steerMotorsRoutine = new SysIdRoutine(
                new SysIdRoutine.Config(
                        Units.Volts.of(0.5).per(Units.Second), //set if needed
                        Units.Volts.of(4), //set if needed
                        null, //set if needed
                        (state) -> Logger.recordOutput("SysIDStates/Steer", state.toString())
                ),
                new SysIdRoutine.Mechanism(
                        driveBase::runSYSIDSteer,
                        null, //should be null (use advantage kit)
                        driveBase
                ));

        SwerveModuleVelocity[] driveRoutineStates = new SwerveModuleVelocity[4];

        for (int i = 0; i < 4; i++) {
            driveRoutineStates[i] = new SwerveModuleVelocity(0, Rotation2d.fromDegrees(0));
        }

        driveMotorsRoutine = new SysIdRoutine(
                new SysIdRoutine.Config(
                    Units.Volts.of(0.5).per(Units.Second), //set if needed
                    Units.Volts.of(4), //set if needed
                        null, //set if needed
                        (state) -> Logger.recordOutput("SysIDStates/Drive", state.toString())
                ),
                new SysIdRoutine.Mechanism(
                        (voltage) -> {
                            Rotation2d angle = controllerAngle.get();

                            for (int i = 0; i < 4; i++) {
                                driveRoutineStates[i].angle = angle;
                                driveRoutineStates[i].velocity = voltage.baseUnitMagnitude();
                            }

                            driveBase.driveSysID(driveRoutineStates);
                        },
                        null, //should be null (use advantage kit)
                        driveBase
                ));

        SwerveModuleVelocity[] ThetaRoutineStates = new SwerveModuleVelocity[4];

        ThetaRoutineStates[0] = new SwerveModuleVelocity(0, Rotation2d.fromDegrees(135)); //front left
        ThetaRoutineStates[1] = new SwerveModuleVelocity(0, Rotation2d.fromDegrees(45)); //front right
        ThetaRoutineStates[2] = new SwerveModuleVelocity(0, Rotation2d.fromDegrees(225)); //back left
        ThetaRoutineStates[3] = new SwerveModuleVelocity(0, Rotation2d.fromDegrees(315)); //back right

        ThetaRoutine = new SysIdRoutine(
                new SysIdRoutine.Config(
                    Units.Volts.of(0.4).per(Units.Second), //set if needed
                    Units.Volts.of(4), //set if needed
                        Units.Seconds.of(10), //set if needed
                        (state) -> Logger.recordOutput("SysIDStates/Theta", state.toString())
                ),
                new SysIdRoutine.Mechanism(
                        (voltage) -> {
                            for (int i = 0; i < 4; i++) {
                                ThetaRoutineStates[i].velocity = voltage.baseUnitMagnitude();
                            }

                            driveBase.driveSysID(ThetaRoutineStates);
                        },
                        null, //should be null (use advantage kit)
                        driveBase
                ));
    }

    //start here:

    /**
     * Get the steer motors routine for the given direction
     * @param direction the direction to get the routine for
     * @return the command to run the routine
     */
    public Command getSteerMotorsRoutineDynamic(SysIdRoutine.Direction direction) {
        return steerMotorsRoutine.dynamic(direction);
    }

    /**
     * Get the drive motors routine for the given direction
     * the routine will run the drive motors at the given voltage and steer the robot with the controller (field oriented)
     * @param direction the direction to get the routine for
     * @return the command to run the routine
     */
    public Command getDriveMotorsRoutineDynamic(SysIdRoutine.Direction direction) {
        return driveMotorsRoutine.dynamic(direction).beforeStarting(() -> currentDirection = direction);
    }

    /**
     * Get the theta routine for the given direction
     * the routine will run the robot in the theta direction with the given voltage (positive is counter-clockwise)
     * @param direction the direction to get the routine for
     * @return the command to run the routine
     */
    public Command getThetaRoutineDynamic(SysIdRoutine.Direction direction) {
        return ThetaRoutine.dynamic(direction);
    }

    /**
     * Get the steer motors routine for the given direction
     * the routine will run the steer motors at a quasistatic voltage
     * @param direction the direction to get the routine for
     * @return the command to run the routine
     */
    public Command getSteerMotorsRoutineQuasistatic(SysIdRoutine.Direction direction) {
        return steerMotorsRoutine.quasistatic(direction);
    }

    /**
     * Get the drive motors routine for the given direction
     * the routine will run the drive motors at a quasistatic voltage and steer the robot with the controller (field oriented)
     * @param direction the direction to get the routine for
     * @return the command to run the routine
     */
    public Command getDriveMotorsRoutineQuasistatic(SysIdRoutine.Direction direction) {
        return driveMotorsRoutine.quasistatic(direction).beforeStarting(() -> currentDirection = direction);
    }

    /**
     * Get the theta routine for the given direction
     * the routine will run the robot in the theta direction at a quasistatic voltage (positive is counter-clockwise)
     * @param direction the direction to get the routine for
     * @return the command to run the routine\[]
     * 
     */
    public Command getThetaRoutineQuasistatic(SysIdRoutine.Direction direction) {
        return ThetaRoutine.quasistatic(direction);
    }
}
