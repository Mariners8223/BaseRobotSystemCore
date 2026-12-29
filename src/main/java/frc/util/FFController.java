package frc.util;

import edu.wpi.first.util.sendable.Sendable;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.util.sendable.SendableRegistry;
import frc.util.MarinersController.MarinersController;
import frc.util.MarinersController.MarinersController.GravityType;
import edu.wpi.first.math.util.Units;


public class FFController implements Sendable, AutoCloseable {
    private static int instances;

    private double m_ks;

    private double m_kv;

    private double m_ka;

    private double m_kg;

    private MarinersController.GravityType m_gravityType;

    private volatile double m_lastOutput;

    public FFController(double ks, double kv, double ka) {
        this(ks, kv, ka, 0, MarinersController.GravityType.NONE);
    }

    @SuppressWarnings("this-escape")
    public FFController(double ks, double kv, double ka, double kg, MarinersController.GravityType gravityType) {
        m_ks = ks;
        m_kv = kv;
        m_ka = ka;
        m_kg = kg;
        m_gravityType = gravityType;
        if (ks < 0.0) {
            throw new IllegalArgumentException("Ks must be a non-negative number!");
        }
        if (kv < 0.0) {
            throw new IllegalArgumentException("Kv must be a non-negative number!");
        }
        if (ka < 0.0) {
            throw new IllegalArgumentException("Ka must be a non-negative number!");
        }
        if (kg < 0.0) {
            throw new IllegalArgumentException("Kg must be a positive number!");
        }
        java.util.Objects.requireNonNull(gravityType, "Gravity type cannot be null");
        
        instances++;
        SendableRegistry.addLW(this, "FFController", instances);
    }

    @Override
    public void close() {
        SendableRegistry.remove(this);
    }
    
    public void setFF(double ks, double kv, double ka) {
        setS(ks);
        setV(kv);
        setA(ka);
    }

    /**
    * Sets the static gain of the feedforward controller.
    *
    * @param ks The static gain. Must be >= 0.
    */
    public void setS(double ks) {
        if (ks < 0.0 || Double.isNaN(ks)) {
            throw new IllegalArgumentException("Ks must be a zero or positive number!");
        }
        m_ks = ks;
    }

    /**
    * Sets the velocity gain of the feedforward controller.
    *
    * @param kv The velocity gain. Must be >= 0.
    */
    public void setV(double kv) {
        if (kv < 0.0 || Double.isNaN(kv)) {
            throw new IllegalArgumentException("Kv must be a zero or positive number!");
        }
        m_kv = kv;
    }

    /**
    * Sets the acceleration gain of the feedforward controller.
    *
    * @param ka The acceleration gain. Must be >= 0.
    */
    public void setA(double ka) {
        if (ka < 0.0 || Double.isNaN(ka)) {
            throw new IllegalArgumentException("Ka must be a zero or positive number!");
        }
        m_ka = ka;
    }

    /**
    * Sets the gravity gain of the feedforward controller.
    *
    * @param kg The gravity gain. Must be >= 0.
    */
    public void setG(double kg) {
        if (kg < 0.0 || Double.isNaN(kg)) {
            throw new IllegalArgumentException("Kg must be a zero or positive number!");
        }
        m_kg = kg;
    }

    /**
    * Sets the gravity compensation type used by the feedforward controller.
    *
    * @param gravityType The gravity compensation type. Must be one of {@link MarinersController.GravityType#NONE},
    *                    {@link MarinersController.GravityType#PIVOT}, or {@link MarinersController.GravityType#ELEVATOR}.
    */
    public void setGtype(MarinersController.GravityType gravityType) {
        m_gravityType = gravityType;
    }

    /**
    * Get the static gain.
    *
    * @return static gain
    */
    public double getKS() {
        return m_ks;
    }

    /*
    * Get the velocity gain.
    *
    * @return velocity gain
    */
    public double getKV() {
        return m_kv;
    }

    /**
    * Get the acceleration gain.
    *
    * @return acceleration gain
    */
    public double getKA() {
        return m_ka;
    }

    /**
    * Get the gravity gain.
    *
    * @return gravity gain
    */
    public double getKG() {
        return m_kg;
    }

    /**
    * Get the gravity compensation type.
    *
    * @return gravity compensation type
    */
    public MarinersController.GravityType getGravityType() {
        return m_gravityType;
    }   

    /**
    * Calculates the feedforward voltage.
    *
    * <p>Computes kS * sign(v) + kV * v + kA * a + gravity, where gravity is 0 for
    * {@link MarinersController.GravityType#NONE}, kG for {@link MarinersController.GravityType#ELEVATOR}, and kG * cos(position) for
    * {@link MarinersController.GravityType#PIVOT}.
    *
    * @param velocitySetpoint The TARGET velocity (from the setpoint or motion profile), not the measured one.
    * @param accelerationSetpoint The TARGET acceleration (from the motion profile), or 0 if none.
    * @param measuredPosition The MEASURED position. Only used for {@link MarinersController.GravityType#PIVOT}
    * (rotations, 0 = horizontal); ignored otherwise.
    * @return The feedforward output in volts.
    */

    public double calculate(double velocitySetpoint, double accelerationSetpoint, double measuredPosition) {
        double staticV = Math.abs(velocitySetpoint) < 1e-3 ? 0 : m_ks * Math.signum(velocitySetpoint);
        double gravityV = switch (m_gravityType) {
            case NONE -> 0.0;
            case PIVOT -> calculateGravity(measuredPosition);
            case ELEVATOR -> m_kg;
        };
        m_lastOutput  = staticV + gravityV + m_kv * velocitySetpoint + m_ka * accelerationSetpoint;
        return m_lastOutput;
    }

    /**
    * Calculates the feedforward voltage.
    *
    * <p>Computes kS * sign(v) + kV * v + kA * a + gravity, where gravity is 0 for
    * {@link MarinersController.GravityType#NONE}, kG for {@link MarinersController.GravityType#ELEVATOR}, and kG * cos(position) for
    * {@link MarinersController.GravityType#PIVOT}.
    *
    * @param velocitySetpoint The TARGET velocity (from the setpoint or motion profile), not the measured one.
    * @param accelerationSetpoint The TARGET acceleration (from the motion profile), or 0 if none.
    * @return The feedforward output in volts.
    */

    public double calculate(double velocitySetpoint, double accelerationSetpoint) {
        m_lastOutput = calculate(velocitySetpoint, accelerationSetpoint, 0);
        return m_lastOutput;
    }

    /**
    * Calculates the feedforward voltage.
    *
    * <p>Computes kS * sign(v) + kV * v + kA * a + gravity, where gravity is 0 for
    * {@link MarinersController.GravityType#NONE}, kG for {@link MarinersController.GravityType#ELEVATOR}, and kG * cos(position) for
    * {@link MarinersController.GravityType#PIVOT}.
    *
    * @param velocitySetpoint The TARGET velocity (from the setpoint or motion profile), not the measured one.
    * @return The feedforward output in volts.
    */

    public double calculate(double velocitySetpoint) {
        m_lastOutput  = calculate(velocitySetpoint, 0, 0);
        return m_lastOutput;
    }

    /**
    * Calculates the static friction feedforward voltage.
    *
    * <p>Used for position control with no planned velocity. Returns kS in the direction of the
    * error, or 0 when the error is small enough to count as on target.
    *
    * @param error The position error (setpoint - measurement), already wrapped if the mechanism
    *              is continuous (for example {@code pidController.getError()}).
    * @return The static feedforward voltage, representing the voltage required to overcome friction
    *         toward the setpoint.
    */

    public double calculateStatic(double error, double tolerance, double measuredPosition) {
        double staticV = Math.abs(error) <= Math.max(tolerance, 1e-4) ? 0 : m_ks * Math.signum(error);
        m_lastOutput = staticV + calculateGravity(measuredPosition);
        return m_lastOutput;
    }

    /** the voltage needed to hold against gravity */
    public double calculateGravity(double measuredPosition) {
    return switch (m_gravityType) {
        case NONE -> 0.0;
        case PIVOT -> m_kg * Math.cos(Units.rotationsToRadians(measuredPosition));
        case ELEVATOR -> m_kg;
    };
    }

    public double getLastOutput() {
        return m_lastOutput;
    }

    /** Resets the previous output. */
    public void reset() {
        m_lastOutput = 0;
    }

    @Override
    public void initSendable(SendableBuilder builder) {
        builder.setSmartDashboardType("FFController");
        builder.addDoubleProperty("output", this::getLastOutput, null);  
    }
}
