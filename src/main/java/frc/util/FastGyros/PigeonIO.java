package frc.util.FastGyros;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.Pigeon2;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.units.measure.LinearAcceleration;
import frc.util.CanConfig;

public class PigeonIO extends GyroIO{

    private final Pigeon2 pigeon;

    /** Converts the Pigeon's g units to m/s^2 (see updateInputs). */
    private static final double G_TO_METERS_PER_SECOND_SQUARED = 9.80665;

    private final BaseStatusSignal[] signals;

    private final StatusSignal<Angle> yaw;
    private final StatusSignal<Angle> pitch;
    private final StatusSignal<Angle> roll;
    private final StatusSignal<LinearAcceleration> accelerationX;
    private final StatusSignal<LinearAcceleration> accelerationY;
    private final StatusSignal<AngularVelocity> yawRate;


    public PigeonIO(int canID) {
        this(CanConfig.DEFAULT_PORT, canID);
    }

    /**
     * @param canPort the Systemcore CAN port the pigeon is wired to
     * @param canID the id of the pigeon
     */
    public PigeonIO(CANPort canPort, int canID) {
        pigeon = new Pigeon2(canID, CanConfig.ctreBus(canPort));

        yaw = pigeon.getYaw();
        pitch = pigeon.getPitch();
        roll = pigeon.getRoll();
        accelerationX = pigeon.getAccelerationX();
        accelerationY = pigeon.getAccelerationY();
        yawRate = pigeon.getAngularVelocityZProj(); // the World signals are slow by default since Phoenix 2027, Proj replaces them

        // twice the speed of the robot loop, so the heading is at most 10 ms old
        yaw.setUpdateFrequency(100);
        pitch.setUpdateFrequency(50);
        roll.setUpdateFrequency(50);
        // a collision is a short spike, so a slower signal could miss it
        accelerationX.setUpdateFrequency(100);
        accelerationY.setUpdateFrequency(100);
        yawRate.setUpdateFrequency(100);

        pigeon.optimizeBusUtilization();

        signals = new BaseStatusSignal[]{yaw, pitch, roll, accelerationX, accelerationY, yawRate};
    }

    @Override
    public void updateInputs() {
        BaseStatusSignal.refreshAll(signals);

        inputs.angle = Rotation2d.fromDegrees(this.yaw.getValueAsDouble());
        inputs.yaw = -this.yaw.getValueAsDouble();
        inputs.pitch = this.pitch.getValueAsDouble();
        inputs.roll = this.roll.getValueAsDouble();
        inputs.yawRate = -this.yawRate.getValueAsDouble();
        // the Pigeon measures in g, and GyroIO promises m/s^2
        inputs.accelerationX = this.accelerationX.getValueAsDouble() * G_TO_METERS_PER_SECOND_SQUARED;
        inputs.accelerationY = this.accelerationY.getValueAsDouble() * G_TO_METERS_PER_SECOND_SQUARED;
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
        return inputs.pitch;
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
        pigeon.setYaw(newAngle.getDegrees());
    }
}
