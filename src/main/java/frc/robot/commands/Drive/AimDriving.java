// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands.Drive;

import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.command2.Command;
import org.wpilib.command2.button.CommandDualSenseController;
import frc.robot.Robot;
import frc.robot.subsystems.DriveTrain.DriveBase;
import frc.robot.subsystems.DriveTrain.DriveBaseConstants;
import frc.robot.subsystems.DriveTrain.SwerveModules.DevBotConstants;

import java.util.function.DoubleSupplier;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class AimDriving extends Command {
    private final DriveBase driveBase;
    private final CommandDualSenseController controller;
    private static double MAX_FREE_WHEEL_SPEED;

    DoubleSupplier angleSupplier;
    PIDController thetaController = DriveBaseConstants.PathPlanner.THETA_PID.createPIDController();

    public AimDriving(DriveBase driveBase, CommandDualSenseController controller, DoubleSupplier angleSupplier) {
        this.driveBase = driveBase;
        this.controller = controller;
        this.angleSupplier = angleSupplier;
        addRequirements(this.driveBase);
        setName("AimDriving");

        thetaController.enableContinuousInput(-Math.PI, Math.PI);

        MAX_FREE_WHEEL_SPEED = DevBotConstants.MAX_WHEEL_LINEAR_VELOCITY;
    }

    @Override
    public void initialize() {
        driveBase.drive(new ChassisVelocities());
        thetaController.reset();
    }

    public static double deadBand(double value) {
        return Math.abs(value) > 0.1 ? value : 0;
    }

    @Override
    public void execute() {
        thetaController.setSetpoint(angleSupplier.getAsDouble());

        double R2Axis  = 1 - controller.getR2();

        if(R2Axis <= 0.1) R2Axis = 0.1;

        //sets the value of the 3 vectors we need (accounting for drift)
        double leftX = -deadBand(controller.getLeftY());
        double leftY = -deadBand(controller.getLeftX());

        leftX *= R2Axis * MAX_FREE_WHEEL_SPEED;
        leftY *= R2Axis * MAX_FREE_WHEEL_SPEED;

        ChassisVelocities fieldRelativeSpeeds = new ChassisVelocities(leftX, leftY, thetaController.calculate(driveBase.getPose().getRotation().getRadians()));

        //fix: CHANGE: getRotation2d() -> getHeading().
        // REASON: DriveBase.reset() no longer resets the gyro, so the raw gyro is no longer the field heading. getHeading() is.
        //fix: PREVIOUS VERSION (before the fix):
        //    Rotation2d gyroAngle = driveBase.getRotation2d();
        Rotation2d gyroAngle = driveBase.getHeading();
        if(Robot.isBlueAlliance) gyroAngle = gyroAngle.plus(Rotation2d.PI); // since 2027 +X points at the blue wall

        ChassisVelocities robotRelativeSpeeds = fieldRelativeSpeeds.toRobotRelative(gyroAngle);

        //drives the robot with the values
        driveBase.drive(robotRelativeSpeeds);
    }

    @Override
    public void end(boolean interrupted){
        driveBase.drive(new ChassisVelocities());
    }
}
