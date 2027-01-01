package frc.robot.commands.Drive;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandPS5Controller;
import frc.robot.Robot;
import frc.robot.subsystems.DriveTrain.DriveBase;
import frc.robot.subsystems.DriveTrain.DriveBaseConstants;

import frc.robot.subsystems.DriveTrain.SwerveModules.DevBotConstants;

import static frc.robot.subsystems.DriveTrain.DriveBaseConstants.DISTANCE_BETWEEN_WHEELS_HORIZONTAL;
import static frc.robot.subsystems.DriveTrain.DriveBaseConstants.DISTANCE_BETWEEN_WHEELS_VERTICAL;

public class DriveCommand extends Command {

    private final DriveBase driveBase;
    private final CommandPS5Controller controller;
    private static double MAX_FREE_WHEEL_SPEED;
    private static double MAX_OMEGA_RAD_PER_SEC;
    public static double driveBaseRadius = Math.hypot(DISTANCE_BETWEEN_WHEELS_HORIZONTAL / 2, DISTANCE_BETWEEN_WHEELS_VERTICAL / 2);

    public DriveCommand(DriveBase driveBase, CommandPS5Controller controller) {
        this.driveBase = driveBase;
        this.controller = controller;
        addRequirements(this.driveBase);
        setName("DriveCommand");

        MAX_FREE_WHEEL_SPEED = DevBotConstants.MAX_WHEEL_LINEAR_VELOCITY;
        MAX_OMEGA_RAD_PER_SEC = MAX_FREE_WHEEL_SPEED / driveBaseRadius;
    }

    @Override
    public void initialize() {
        driveBase.drive(new ChassisSpeeds());
    }

    public static void slowSpeed(){
        MAX_FREE_WHEEL_SPEED = DevBotConstants.MAX_WHEEL_LINEAR_VELOCITY * 0.63;//3ms

        MAX_OMEGA_RAD_PER_SEC = MAX_FREE_WHEEL_SPEED / driveBaseRadius;
    }

    public static void fullSpeed(){
        MAX_FREE_WHEEL_SPEED = DevBotConstants.MAX_WHEEL_LINEAR_VELOCITY;

        MAX_OMEGA_RAD_PER_SEC = MAX_FREE_WHEEL_SPEED / driveBaseRadius;
    }


    @Override
    public void execute() {
        //calculates a value from 1 to the max wheel speed based on the R2 axis
        // double R2Axis = (1 - (0.5 + controller.getR2Axis() / 2)) * (driveBase.MAX_FREE_WHEEL_SPEED - 1) + 1;
        // double R2Axis  = 1 - (0.5 + controller.getRightTriggerAxis() / 2);
        double R2Axis  = 1 - controller.getR2Axis();

        if(R2Axis <= 0.5) {
            R2Axis = 0.5;
        }

        //ignores very small stick movements, because a stick never returns to exactly 0
        double leftX = -MathUtil.applyDeadband(controller.getLeftY(), DriveBaseConstants.STICK_DEADBAND);
        double leftY = -MathUtil.applyDeadband(controller.getLeftX(), DriveBaseConstants.STICK_DEADBAND);
        double rightX = -MathUtil.applyDeadband(controller.getRightX(), DriveBaseConstants.STICK_DEADBAND);

        leftX *= R2Axis * MAX_FREE_WHEEL_SPEED;
        leftY *= R2Axis * MAX_FREE_WHEEL_SPEED;
        rightX *= R2Axis * MAX_OMEGA_RAD_PER_SEC;

        ChassisSpeeds fieldRelativeSpeeds = new ChassisSpeeds(leftX, leftY, rightX);

        // uses the field heading. The raw gyro is never reset, so it has an unknown offset from the field
        Rotation2d gyroAngle = driveBase.getHeading();

        if(Robot.isRedAlliance()) gyroAngle = gyroAngle.plus(Rotation2d.kPi); // +X points at the red wall, away from blue drivers

        ChassisSpeeds robotRelativeSpeeds = ChassisSpeeds.fromFieldRelativeSpeeds(fieldRelativeSpeeds, gyroAngle);

        //drives the robot with the values
        driveBase.drive(robotRelativeSpeeds);
    }

    // the motors keep their last speed, so without this the robot keeps driving when another command takes over
    @Override
    public void end(boolean interrupted) {
        driveBase.drive(new ChassisSpeeds());
    }
}
