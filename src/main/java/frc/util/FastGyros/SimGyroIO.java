package frc.util.FastGyros;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.littletonrobotics.junction.LoggedRobot;

import java.util.function.Supplier;

public class SimGyroIO extends GyroIO{

    private final Supplier<Twist2d> twistSupplier;
    private final Supplier<ChassisVelocities> chassisSpeedsSupplier;

    private double prevVelocityX = 0;
    private double prevVelocityY = 0;

    public SimGyroIO(Supplier<Twist2d> twistSupplier, Supplier<ChassisVelocities> chassisSpeedsSupplier) {
        this.twistSupplier = twistSupplier;
        this.chassisSpeedsSupplier = chassisSpeedsSupplier;
    }

    @Override
    public void updateInputs() {
        Twist2d twist = twistSupplier.get();
        ChassisVelocities chassisSpeeds = chassisSpeedsSupplier.get();

        inputs.angle = Rotation2d.fromRadians(twist.dtheta + inputs.angle.getRadians());
        inputs.yaw = -inputs.angle.getDegrees();

        inputs.accelerationX = (chassisSpeeds.vx - prevVelocityX) / LoggedRobot.defaultPeriodSecs;
        inputs.accelerationY = (chassisSpeeds.vy - prevVelocityY) / LoggedRobot.defaultPeriodSecs;

        prevVelocityX = chassisSpeeds.vx;
        prevVelocityY = chassisSpeeds.vy;

        // GyroIO promises degrees per second, right positive
        inputs.yawRate = -Math.toDegrees(twist.dtheta / LoggedRobot.defaultPeriodSecs);
    }

    @Override
    public Rotation2d getRotation2d() {
        return inputs.angle;
    }

    @Override
    public double getYaw() {
        return inputs.yaw;
    }

    @Override
    public double getYawRate() {
        return inputs.yawRate;
    }

    @Override
    public double getPitch() {
        return inputs.pitch; // 0 in simulation, and the logged value in replay
    }

    @Override
    public double getRoll() {
        return inputs.roll;
    }

    @Override
    public double getAccelerationX() {
        return inputs.accelerationX;
    }

    @Override
    public double getAccelerationY() {
        return inputs.accelerationY;
    }

    @Override
    public void reset(Rotation2d newAngle) {
        inputs.angle = newAngle;
    }
}
