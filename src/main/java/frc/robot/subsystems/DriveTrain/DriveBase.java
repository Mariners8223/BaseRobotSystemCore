// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.DriveTrain;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.kinematics.*;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.subsystems.DriveTrain.SwerveModules.DevBotConstants;
import frc.robot.subsystems.DriveTrain.SwerveModules.SwerveModule;
import frc.util.FastGyros.GyroIO;
import frc.util.FastGyros.PigeonIO;
import frc.util.FastGyros.SimGyroIO;

import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Robot;


/**
 * The DriveBase class represents the drivetrain of the robot.
 * It controls the movement and positioning of the robot using swerve drive.
 */
public class DriveBase extends SubsystemBase {
    /**
     * the array of the modules themselves
     */
    private final SwerveModule[] modules = new SwerveModule[4];

    /**
     * the kinematics of the swerve drivetrain (how the modules are placed and calculating the kinematics)
     */
    private final SwerveDriveKinematics driveTrainKinematics = new SwerveDriveKinematics(DriveBaseConstants.MODULE_TRANSLATIONS);

    /**
     * a variable representing the deltas of the modules (how much they have moved since the last update)
     */
    private final SwerveModulePosition[] moduleDeltas =
            new SwerveModulePosition[]{new SwerveModulePosition(), new SwerveModulePosition(), new SwerveModulePosition(), new SwerveModulePosition()};

    /**
     * the pose estimator of the drive base (takes the odometry (which is wheel distance and gyro)
     * and calculates the pose of the robot and also can take vision measurements)
     */
    private final SwerveDrivePoseEstimator poseEstimator =
            new SwerveDrivePoseEstimator(driveTrainKinematics, Rotation2d.kZero, moduleDeltas, Pose2d.kZero);

    /**
     * the gyro of the robot. it can be navx or pigeon 2
     */
    private final GyroIO gyro;

    /**
     * the current states of the modules (SwerveModule logs them as inputs)
     */
    private final SwerveModuleState[] currentStates =
            new SwerveModuleState[]{new SwerveModuleState(), new SwerveModuleState(), new SwerveModuleState(), new SwerveModuleState()};

    /**
     * the max speed the wheels can spin (drive motor at max speed)
     */
    public final double MAX_FREE_WHEEL_SPEED = DevBotConstants.MAX_WHEEL_LINEAR_VELOCITY;

    /**
     * the target states of the modules (the states the modules should be in)
     */
    private SwerveModuleState[] targetStates =
            new SwerveModuleState[]{new SwerveModuleState(), new SwerveModuleState(), new SwerveModuleState(), new SwerveModuleState()};


    /**
     * the current pose of the robot (the position and rotation of the robot)
     */
    private Pose2d currentPose = new Pose2d();

    /**
     * if the pose was reset or corrected by vision since the robot started.
     * Until then, the robot is assumed to be facing away from its driver
     */
    private boolean isPoseKnown = false;

    /** the alliance that the heading was guessed for. An unknown alliance counts as blue, the same as in the drive commands */
    private boolean isHeadingForRed = false;

    /**
     * The last time (robot timestamp in seconds) a collision or a wheel slip was detected (Orbit 1690 idea).
     * Vision uses this to trust the camera more for a short time after the wheels "lied" (see updateOdometryTrust()).
     */
    private double lastOdometryUntrustedTime = Double.NEGATIVE_INFINITY;

    /**
     * Creates a new DriveBase.
     */
    public DriveBase() {
        modules[0] = new SwerveModule(SwerveModule.ModuleName.Front_Left);
        modules[1] = new SwerveModule(SwerveModule.ModuleName.Front_Right);
        modules[2] = new SwerveModule(SwerveModule.ModuleName.Back_Left);
        modules[3] = new SwerveModule(SwerveModule.ModuleName.Back_Right);

        if (RobotBase.isReal()) {
            gyro = switch (Constants.ROBOT_TYPE) {
                case DEVELOPMENT, COMPETITION -> new PigeonIO(DriveBaseConstants.PIGEON_ID);
                case REPLAY -> throw new IllegalArgumentException("Robot cannot be replay if it's real");
            };
            gyro.reset(new Rotation2d());
        } else gyro = new SimGyroIO(() -> driveTrainKinematics.toTwist2d(moduleDeltas), this::getChassisSpeeds);

        SmartDashboard.putData("Gyro", gyro);

        for (int i = 0; i < 4; i++) modules[i].resetDriveEncoder();

        setModulesBrakeMode(true);
    }


    /**
     * resets only the direction of the robot, it should be facing away from the driver
     * (blue drivers look at the red wall, which is 0 degrees, and red drivers look at the blue wall, which is 180 degrees)
     */
    public Command resetOnlyDirection() {
        return new InstantCommand(() -> {
            setPose(new Pose2d(getPose().getTranslation(), getDirectionAwayFromDriver()));

            // this direction depends on the alliance, so it has to turn around if the alliance changes
            isHeadingForRed = Robot.isRedAlliance();
            isPoseKnown = false;
        }).withName("Reset Only Direction").ignoringDisable(true);
    }

    /** the direction the driver looks at (an unknown alliance counts as blue, the same as in the drive commands) */
    private static Rotation2d getDirectionAwayFromDriver() {
        return Robot.isRedAlliance() ? Rotation2d.kPi : Rotation2d.kZero;
    }

    public void setModulesBrakeMode(boolean isBrake) {
        for (int i = 0; i < 4; i++) {
            modules[i].setIdleMode(isBrake);
        }
    }

    /**
     * resets the robot to a new pose
     *
     * @param newPose the new pose the robot should be in
     */
    public void reset(Pose2d newPose) {
        setPose(newPose);
        isPoseKnown = true;
    }

    private void setPose(Pose2d newPose) {
        // never reset the gyro itself: the pose estimator keeps the offset between the gyro and the field, so vision can still
        // correct a wrong heading. Pigeon setYaw() also only shows up a loop later, which makes the heading jump.
        // use the positions that periodic() already read. Reading the modules again would call Logger.processInputs twice in one
        // loop, which breaks log replay.
        SwerveModulePosition[] currentPositions = new SwerveModulePosition[4];
        for (int i = 0; i < 4; i++) currentPositions[i] = positions[i].copy();

        poseEstimator.resetPosition(gyro.getRotation2d(), currentPositions, newPose);

        currentPose = newPose;
    }

    /**
     * gets the acceleration of the robot in the X direction
     *
     * @return the acceleration of the robot in the X direction m/s^2
     */
    public double getXAcceleration() {
        return gyro.getAccelerationX();
    }

    /**
     * gets the acceleration of the robot in the Y direction
     *
     * @return the acceleration of the robot in the Y direction m/s^2
     */
    public double getYAcceleration() {
        return gyro.getAccelerationY();
    }

    /**
     * returns the RAW rotation reported by the gyro.
     * The gyro is never reset, so this has an unknown offset from the
     * field. For anything field-relative use {@link #getHeading()}.
     *
     * @return Rotation2d reported by the gyro (raw, not field-relative)
     */
    public Rotation2d getRotation2d() {
        return gyro.getRotation2d();
    }

    /**
     * The robot's FIELD heading from the pose estimator (gyro + software offset + multi-tag vision).
     * Use this for anything field-relative: vision corrects it, so a wrong heading heals by itself.
     *
     * @return the field-relative heading of the robot (CCW positive, 0 = facing the red alliance wall)
     */
    public Rotation2d getHeading() {
        return currentPose.getRotation();
    }

    /**
     * returns the current angle of the robot
     *
     * @return the angle of the robot (left is positive) IN DEGREES
     */
    public double getAngle() {
        return getHeading().getDegrees();
    }

    /**
     * Vision uses this to throw out frames while spinning fast.
     *
     * @return the yaw rate in degrees per second (right is positive)
     */
    public double getYawRateDegPerSec() {
        return gyro.getYawRate();
    }

    /**
     * Vision uses this to throw out frames while the robot is tilted.
     * Check "Vision/Tilt deg" in the log reads about 0 on a flat floor. If the Pigeon is mounted tilted,
     * set its MountPose config, otherwise every vision frame would be rejected as "Robot Tilted".
     *
     * @return max(|pitch|, |roll|) in degrees
     */
    public double getTiltDeg() {
        return Math.max(Math.abs(gyro.getPitch()), Math.abs(gyro.getRoll()));
    }

    /**
     * Seconds since the last detected collision or wheel slip
     * (a very big number if there was none yet).
     *
     * @return seconds since the odometry was last known to be unreliable
     */
    public double getSecondsSinceOdometryUntrusted() {
        return Timer.getTimestamp() - lastOdometryUntrustedTime;
    }

    /**
     * Detects moments when the wheel odometry is probably wrong (Orbit 1690 idea).
     * A hit from another robot moves us without the wheels turning, and a slipping wheel counts distance that
     * was never driven. Both make the pose wrong, and with normal std devs vision fixes it slowly. Nothing is reset
     * here, it only records the time, and Vision then trusts the camera more for a short time.
     * <p>
     * 1. Collision: the Pigeon's horizontal acceleration goes above COLLISION_THRESHOLD_G (normal driving stays well below).
     *    Note: the Pigeon's acceleration includes gravity, so tilting on the bump adds a little (about 0.26 g at 15 deg).
     * <p>
     * 2. Slip (simple version): every wheel's velocity = robot driving velocity + a part that comes from the robot
     *    turning. We remove the turning part (using the GYRO's turn rate, which doesn't slip). What's left must be the
     *    same for all 4 wheels. A wheel that is far from the average is slipping.
     *    Limitation: if all 4 wheels slip by the same amount (hard acceleration on all wheels) this can't see it.
     * <p>
     * In simulation the acceleration is calculated from the wheel speeds, so it may sometimes "detect" collisions.
     * That is harmless (it only makes vision trusted more for 1 second).
     */
    private void updateOdometryTrust() {
        // 1. collision
        double accelerationG = Math.hypot(gyro.getAccelerationX(), gyro.getAccelerationY()) / 9.80665;
        boolean collision = accelerationG > DriveBaseConstants.OdometryTrust.COLLISION_THRESHOLD_G;

        // 2. slip
        double omegaRadPerSec = -Math.toRadians(gyro.getYawRate()); // getYawRate() is right positive, kinematics needs left positive
        Translation2d[] drivingVelocities = new Translation2d[4];
        Translation2d average = new Translation2d();
        for (int i = 0; i < 4; i++) {
            SwerveModuleState state = currentStates[i];
            Translation2d wheelVelocity = new Translation2d(state.speedMetersPerSecond, state.angle);

            // the velocity this wheel gets only from the robot turning (omega x r)
            Translation2d r = DriveBaseConstants.MODULE_TRANSLATIONS[i];
            Translation2d fromTurning = new Translation2d(-omegaRadPerSec * r.getY(), omegaRadPerSec * r.getX());

            drivingVelocities[i] = wheelVelocity.minus(fromTurning);
            average = average.plus(drivingVelocities[i].div(4));
        }
        double maxDeviation = 0;
        for (Translation2d v : drivingVelocities) maxDeviation = Math.max(maxDeviation, v.getDistance(average));
        boolean skid = maxDeviation > DriveBaseConstants.OdometryTrust.SKID_THRESHOLD_MPS;

        if (collision || skid) lastOdometryUntrustedTime = Timer.getTimestamp();

        Logger.recordOutput("DriveBase/Odometry Trust/Acceleration G", accelerationG);
        Logger.recordOutput("DriveBase/Odometry Trust/Skid Deviation mps", maxDeviation);
        Logger.recordOutput("DriveBase/Odometry Trust/Collision Detected", collision);
        Logger.recordOutput("DriveBase/Odometry Trust/Skid Detected", skid);
    }

    public double getVelocity(){
        ChassisSpeeds speed = getChassisSpeeds();

        double totalSpeed = Math.hypot(speed.vxMetersPerSecond, speed.vyMetersPerSecond);

        Logger.recordOutput("DriveBase/velocity", totalSpeed);

        return totalSpeed;
    }

    /**
     * gets the current chassisSpeeds of the robot
     *
     * @return the current chassis speeds
     */
    public ChassisSpeeds getChassisSpeeds() {
        return driveTrainKinematics.toChassisSpeeds(currentStates);
    }

    /**
     * gets the current absolute (field relative) speeds of the robot
     *
     * @return the current chassis speeds
     */
    public ChassisSpeeds getAbsoluteChassisSpeeds() {
        return ChassisSpeeds.fromRobotRelativeSpeeds(getChassisSpeeds(), getHeading());
    }

    /**
     * gets the current pose of the robot
     *
     * @return the current pose of the robot
     */
    public Pose2d getPose() {
        return currentPose;
    }

    public double getDistanceFromPoint2D(Pose2d point) {
        return currentPose.getTranslation().getDistance(point.getTranslation());
    }

    /**
     * Gets the angle from the robot to a Pose on the field
     *
     * @param pose The pose on the field
     * @return The angle between the robot and the pose (in radians)
     */
    public double getAngleToPose(Pose2d pose){
        Rotation2d angleToTarget = new Rotation2d(
            pose.getX() - getPose().getX(),
            pose.getY() - getPose().getY()
        );
        return angleToTarget.getRadians();
    }

    /**
     * updates pose Estimator with vision measurements
     *
     * @param visionPose the pose of the robot from vision
     * @param timeStamp  the time stamp of the vision measurement
     */
    public void addVisionMeasurement(Pose2d visionPose, double timeStamp) {
        poseEstimator.addVisionMeasurement(visionPose, timeStamp);
        isPoseKnown = true;
    }

    /**
     * updates pose Estimator with vision measurements
     *
     * @param visionPose the pose of the robot from vision
     * @param timeStamp  the time stamp of the vision measurement
     * @param stdDevs    the standard deviations of the vision measurements
     */
    public void addVisionMeasurement(Pose2d visionPose, double timeStamp, Matrix<N3, N1> stdDevs) {
        poseEstimator.addVisionMeasurement(visionPose, timeStamp, stdDevs);
        if (Double.isFinite(stdDevs.get(2, 0))) isPoseKnown = true; // an infinite std dev doesn't correct the heading
    }

    /** calculates the state every module needs to be in for the robot to drive at the given speeds */
    private void updateTargetStates(ChassisSpeeds chassisSpeeds) {
        ChassisSpeeds discreteSpeeds = ChassisSpeeds.discretize(chassisSpeeds, LoggedRobot.defaultPeriodSecs);

        targetStates = driveTrainKinematics.toSwerveModuleStates(discreteSpeeds);
        SwerveDriveKinematics.desaturateWheelSpeeds(targetStates, MAX_FREE_WHEEL_SPEED);
    }

    /**
     * drives the robot relative to itself
     * @param chassisSpeeds the target chassis speeds of the robot
     */
    public void drive(ChassisSpeeds chassisSpeeds) {
        updateTargetStates(chassisSpeeds);

        for (int i = 0; i < 4; i++) {
            targetStates[i] = modules[i].run(targetStates[i]);
        }

        Logger.recordOutput("DriveBase/Requested Velocities", chassisSpeeds);
    }

    /**
     * drives the robot relative to itself, with a known acceleration for every module
     * made for path following (see frc.pathplanner.PathPlannerDrive)
     * @param chassisSpeeds the target chassis speeds of the robot
     * @param moduleAccelerations the acceleration of every module in m/s^2, in order of front left, front right, back left, back right
     */
    public void drive(ChassisSpeeds chassisSpeeds, double[] moduleAccelerations) {
        updateTargetStates(chassisSpeeds);

        for (int i = 0; i < 4; i++) {
            targetStates[i] = modules[i].run(targetStates[i], moduleAccelerations[i]);
        }

        Logger.recordOutput("DriveBase/Requested Velocities", chassisSpeeds);
    }

    /**
     * drives the robot with the sysID routine
     * not using module optimizations
     * @param states the states to drive the robot in (speeds is voltage)
     *               in order of front left, front right, back left, back right
     */
    public void driveSysID(SwerveModuleState[] states) {
        if(states == null || states.length != 4) return;

        for (int i = 0; i < 4; i++) {
            modules[i].runSysID(states[i].speedMetersPerSecond, states[i].angle);
        }
    }

    public void runSYSIDSteer(Voltage voltage){
        for (int i = 0; i < 4; i++) {
            modules[i].runSysIDSteer(voltage);
        }
    }

    public Command startModuleDriveCalibration() {
        return new InstantCommand(() -> {
            for (int i = 0; i < 4; i++) {
                modules[i].runDriveCalibration();
            }
        }).withName("start module drive calibration").ignoringDisable(true);
    }

    public Command stopModuleDriveCalibration() {
        return new InstantCommand(() -> {
            for (int i = 0; i < 4; i++) {
                modules[i].stopDriveCalibration();
            }
        }).withName("Stop Module Drive Calibration").ignoringDisable(true);
    }

    public Command startModuleSteerCalibration() {
        return new InstantCommand(() -> {
            for (int i = 0; i < 4; i++) {
                modules[i].runSteerCalibration();
            }
        }).withName("start module steer calibration").ignoringDisable(true);
    }

    public Command stopModuleSteerCalibration() {
        return new InstantCommand(() -> {
            for (int i = 0; i < 4; i++) {
                modules[i].stopSteerCalibration();
            }
        }).withName("Stop Module Steer Calibration").ignoringDisable(true);
    }

    SwerveModulePosition[] previousPositions = new SwerveModulePosition[]{
            new SwerveModulePosition(), new SwerveModulePosition(),
            new SwerveModulePosition(), new SwerveModulePosition()};

    SwerveModulePosition[] positions = new SwerveModulePosition[]{
            new SwerveModulePosition(), new SwerveModulePosition(),
            new SwerveModulePosition(), new SwerveModulePosition()};

    @Override
    public void periodic() {
        for (int i = 0; i < 4; i++) {
            // modulePeriodic() reads the sensors, so it has to run before getCurrentState()
            positions[i] = modules[i].modulePeriodic();
            currentStates[i] = modules[i].getCurrentState();

            moduleDeltas[i] = new SwerveModulePosition(
                    positions[i].distanceMeters - previousPositions[i].distanceMeters,
                    positions[i].angle
            );

            previousPositions[i] = positions[i].copy();
        }

        gyro.update();
        // the driver station often finds out the alliance (or changes it) after the robot started
        if (!isPoseKnown && Robot.isRedAlliance() != isHeadingForRed) {
            isHeadingForRed = !isHeadingForRed;
            setPose(new Pose2d(currentPose.getTranslation(), currentPose.getRotation().plus(Rotation2d.kPi)));
        }

        poseEstimator.update(gyro.getRotation2d(), positions);
        currentPose = poseEstimator.getEstimatedPosition();
        Robot.setRobotPoseOnField(currentPose);

        // after the gyro and the wheels were read
        updateOdometryTrust();

        Logger.recordOutput("DriveBase/estimatedPose", currentPose);
        Logger.recordOutput("DriveBase/ChassisSpeeds", getChassisSpeeds());
        Logger.recordOutput("DriveBase/targetStates", targetStates);

        Logger.recordOutput("DriveBase/CurrentStates", currentStates);
        Logger.recordOutput("DriveBase/Active Command",
                this.getCurrentCommand() != null ? this.getCurrentCommand().getName() : "None");
    }
}
