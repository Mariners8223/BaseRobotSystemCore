package frc.util.MarinersController;

import static org.junit.jupiter.api.Assertions.assertEquals;

import frc.SimTest;
import frc.util.FFGains;
import frc.util.MarinersController.MarinersController.ControlMode;
import frc.util.PIDFGains;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.math.system.DCMotor;

class MarinersSimMotorTest extends SimTest {
    private static final double KV = 0.02; // volts per radian per second
    private static final double KA = 0.002;

    private MarinersSimMotor motor;

    @BeforeEach
    void createMotor() {
        motor = new MarinersSimMotor("Test Motor", DCMotor.getKrakenX60(1), KV, KA, 1, 1);
    }

    /** the feed forward of the motor above, in rotations instead of radians */
    private static FFGains feedForward() {
        return new FFGains(0, KV * 2 * Math.PI, KA * 2 * Math.PI);
    }

    @Test
    void reachesVelocity() {
        motor.setPIDF(new PIDFGains(0.1, 0, 0, feedForward()));

        motor.setReference(20, ControlMode.Velocity);
        step(2);

        assertEquals(20, motor.getVelocity(), 0.5);
    }

    @Test
    void reachesPosition() {
        motor.setPIDF(new PIDFGains(10, 0, 0.5));

        motor.setReference(3, ControlMode.Position);
        step(3);

        assertEquals(3, motor.getPosition(), 0.05);
    }

    @Test
    void profileReachesVelocity() {
        motor.setPIDF(new PIDFGains(0.1, 0, 0, feedForward()));
        motor.setProfile(20, 100);

        motor.setReference(20, ControlMode.ProfiledVelocity);
        step(0.5);
        double halfWay = motor.getVelocity();
        step(2);

        assertEquals(10, halfWay, 3, "the profile should limit the acceleration to 20 rotations per second^2");
        assertEquals(20, motor.getVelocity(), 0.5);
    }

    @Test
    void voltageMovesTheMotor() {
        motor.setVoltage(2);
        step(2);

        assertEquals(2 / KV / (2 * Math.PI), motor.getVelocity(), 0.5);
    }

    @Test
    void disablingStopsTheMotorUntilANewReference() {
        motor.setPIDF(new PIDFGains(0.1, 0, 0, feedForward()));
        motor.setReference(20, ControlMode.Velocity);
        step(2);
        assertEquals(20, motor.getVelocity(), 0.5);

        disable();
        step(3);
        assertEquals(0, motor.getVelocity(), 0.1);

        enable();
        step(2);
        assertEquals(0, motor.getVelocity(), 0.1, "enabling again must not bring the old target back");
    }
}
