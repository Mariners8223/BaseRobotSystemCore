package frc.pathplanner;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.util.PathPlannerLogging;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.system.DCMotor;

import frc.robot.subsystems.DriveTrain.DriveBase;
import frc.robot.subsystems.DriveTrain.DriveBaseConstants;
import frc.robot.subsystems.DriveTrain.SwerveModules.DevBotConstants;
import frc.util.PIDFGains;

import java.util.function.DoubleSupplier;

/**
 * Everything that connects the DriveBase to PathPlanner.
 * <p>
 * PathPlannerLib has no release for WPILib 2027.1-1 yet, so build.gradle leaves this package out until the PathPlanner
 * vendor library is installed. After installing it, call {@link #configure(DriveBase)} once, after creating the DriveBase.
 * <p>
 * The paths and autos in src/main/deploy/pathplanner were drawn with the coordinates of 2026 (0,0 is the blue corner).
 * Since 2027, 0,0 is the center of the field, so they need to be converted before they are used.
 */
public final class PathPlannerDrive {
    private static final ModuleConfig MODULE_CONFIG = new ModuleConfig(
            DevBotConstants.WHEEL_RADIUS_METERS,
            DevBotConstants.MAX_WHEEL_LINEAR_VELOCITY,
            0.9,
            DCMotor.getFalcon500(2),
            DevBotConstants.DRIVE_GEAR_RATIO,
            DevBotConstants.DRIVE_MOTOR_CURRENT_LIMIT,
            1);

    private static final RobotConfig ROBOT_CONFIG = new RobotConfig(
            63,
            6,
            MODULE_CONFIG,
            DriveBaseConstants.MODULE_TRANSLATIONS);

    private static final PathConstraints PATH_CONSTRAINTS = new PathConstraints(
            4,//2
            8,//6.5 //TODO find a good value for this
            10,//9.75
            42);//38 //the constraints for pathPlanner

    private PathPlannerDrive() {}

    /**
     * configures the AutoBuilder of PathPlanner
     *
     * @param driveBase the drive base that will follow the paths
     */
    public static void configure(DriveBase driveBase) {
        RobotConfig config = ROBOT_CONFIG;
        try {
            config = RobotConfig.fromGUISettings();
        } catch (Exception e) {
            e.printStackTrace();
        }

        AutoBuilder.configure(
                driveBase::getPose,
                driveBase::reset,
                driveBase::getChassisSpeeds,
                (speeds, feedforwards) -> driveBase.drive(speeds, feedforwards.accelerationsMPSSq()),
                new PPHolonomicDriveController(
                        createPIDConstants(DriveBaseConstants.PathPlanner.XY_PID),
                        createPIDConstants(DriveBaseConstants.PathPlanner.THETA_PID)),
                config,
                // TODO: check which alliance the paths are drawn for in the PathPlanner release for 2027
                () -> MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED,
                driveBase);

        PathPlannerLogging.setLogTargetPoseCallback(pose -> Logger.recordOutput("Pathplanner/Current Path Target", pose));
        PathPlannerLogging.setLogActivePathCallback(path -> Logger.recordOutput("Pathplanner/Current Path", path.toArray(new Pose2d[0])));
    }

    private static PIDConstants createPIDConstants(PIDFGains gains) {
        return new PIDConstants(gains.getP(), gains.getI(), gains.getD(), Double.POSITIVE_INFINITY);
    }

    /**
     * sets the speed target of the robot during pathplanner driving (overrides the pathplanner)
     * for example used to go towards a note while in-taking
     * @param xSpeed the x speed of the robot in m/s (field relative) (away from the alliance station is positive)
     * @param ySpeed the y speed of the robot in m/s (field relative) (left from the alliance station is positive)
     * @param thetaSpeed the theta speed of the robot in rad/s (left is positive)
     */
    public static void overrideXYThetaSpeeds(DoubleSupplier xSpeed, DoubleSupplier ySpeed, DoubleSupplier thetaSpeed){
        PPHolonomicDriveController.overrideXYFeedback(xSpeed, ySpeed);
        PPHolonomicDriveController.overrideRotationFeedback(thetaSpeed);
    }

    /**
     * sets the speed target of the robot during pathplanner driving (overrides the pathplanner) in field relative speeds
     * for example used to go towards a note while in-taking
     * @param xSpeed the x speed of the robot in m/s (field relative) (away from the alliance station is positive)
     * @param ySpeed the y speed of the robot in m/s (field relative) (left from the alliance station is positive)
     */
    public static void overridePPXSpeeds(DoubleSupplier xSpeed, DoubleSupplier ySpeed){
        PPHolonomicDriveController.overrideXYFeedback(xSpeed, ySpeed);
    }

    /**
     * sets the speed target of the robot during pathplanner driving (overrides the pathplanner) in field relative speeds
     * for example used to go towards a note while in-taking
     * @param xSpeed the x speed of the robot in m/s (field relative) (away from the alliance station is positive)
     */
    public static void overridePPXSpeeds(DoubleSupplier xSpeed){
        PPHolonomicDriveController.overrideXFeedback(xSpeed);
    }

    /**
     * sets the speed target of the robot during pathplanner driving (overrides the pathplanner) in field relative speeds
     * for example used to go towards a note while in-taking
     * @param ySpeed the y speed of the robot in m/s (field relative) (left from the alliance station is positive)
     */
    public static void overridePPYSpeeds(DoubleSupplier ySpeed) {
        PPHolonomicDriveController.overrideYFeedback(ySpeed);
    }

    /**
     * sets the speed target of the robot during pathplanner driving (overrides the pathplanner)
     * for example used to go towards a note while in-taking
     * @param thetaSpeed the theta speed of the robot in rad/s (left is positive)
     */
    public static void overridePPThetaSpeed(DoubleSupplier thetaSpeed){
        PPHolonomicDriveController.overrideRotationFeedback(thetaSpeed);
    }

    /**
     * stops the pathplanner speed overrides (x, y, and theta)
     */
    public static void stopPPOverrides(){
        PPHolonomicDriveController.clearFeedbackOverrides();
    }

    /**
     * stops the pathplanner x speed override
     */
    public static void stopPPXSpeedOverride(){
        PPHolonomicDriveController.clearXFeedbackOverride();
    }

    /**
     * stops the pathplanner y speed override
     */
    public static void stopPPYSpeedOverride(){
        PPHolonomicDriveController.clearYFeedbackOverride();
    }

    /**
     * stops the pathplanner theta speed override
     */
    public static void stopPPThetaSpeedOverride(){
        PPHolonomicDriveController.clearRotationFeedbackOverride();
    }


    /**
     * path finds a path from the current pose to the target pose
     *
     * @param targetPose  the target pose
     * @param endVelocity the velocity the robot should be in when it reaches the end of the path in m/s
     * @return a command that follows a path to the target pose
     */
    public static Command findPath(Pose2d targetPose, double endVelocity) {
        return AutoBuilder.pathfindToPose(targetPose, PATH_CONSTRAINTS, endVelocity);
    }

    /**
     * path finds a path from the current pose to the target pose
     *
     * @param targetPose the target pose
     * @return a command that follows a path to the target pose
     */
    public static Command findPath(Pose2d targetPose) {
        return AutoBuilder.pathfindToPose(targetPose, PATH_CONSTRAINTS);
    }

    /**
     * path finds to a given path then follows that path
     *
     * @param targetPath the path to path finds to and follow
     * @return a command that path finds to a given path then follows that path
     */
    public static Command pathFindToPathAndFollow(PathPlannerPath targetPath) {
        return AutoBuilder.pathfindThenFollowPath(targetPath, PATH_CONSTRAINTS);
    }
}
