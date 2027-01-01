package frc.util.MarinersController;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.concurrent.atomic.AtomicBoolean;
import frc.SimTest;
import frc.util.FFGains;
import frc.util.MarinersController.MarinersController.ControlMode;
import frc.util.MarinersController.MarinersController.GravityType;
import frc.util.PIDFGains;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.math.controller.PIDController;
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
    void followerMovesWithItsLeaderAndIgnoresReferences() {
        MarinersSimMotor follower = new MarinersSimMotor("Test Follower", DCMotor.getKrakenX60(1), KV, KA, 1, 1);
        follower.setMotorAsFollower(motor, true);

        motor.setVoltage(2);
        follower.setVoltage(0);
        follower.stopMotor();
        step(2);

        assertEquals(ControlMode.Follower, follower.getControlMode());
        assertTrue(motor.getVelocity() > 10);
        assertEquals(-motor.getVelocity(), follower.getVelocity(), 0.5);
    }

    @Test
    void softLimitStopsAVelocityProfile() {
        motor.setPIDF(new PIDFGains(0.1, 0, 0, feedForward()));
        motor.setProfile(20, 100);
        motor.enableSoftLimits(-5, 5);

        motor.setReference(5, ControlMode.ProfiledVelocity);
        step(3);

        assertTrue(motor.getPosition() > 5, "it has to reach the limit");
        assertEquals(0, motor.getVelocity(), 0.05);
    }

    @Test
    void softLimitAlsoStopsTheAccelerationOfAVelocity() {
        motor.setPIDF(new PIDFGains(0.1, 0, 0, feedForward()));
        motor.enableSoftLimits(-5, 5);

        motor.setReference(20, ControlMode.Velocity, 50);
        step(4);

        assertTrue(motor.getPosition() > 5, "it has to reach the limit");
        assertEquals(0, motor.getVelocity(), 0.05);
    }

    @Test
    void atSetpointComparesWithTheFinalTarget() {
        motor.setPIDF(new PIDFGains(0.1, 0, 0, feedForward(), 0.5, Double.POSITIVE_INFINITY));
        motor.setProfile(20, 100);

        motor.setReference(20, ControlMode.ProfiledVelocity);
        assertFalse(motor.atSetpoint(), "right after the reference");
        step(0.5);
        assertFalse(motor.atSetpoint(), "half way");
        step(2);
        assertTrue(motor.atSetpoint());
    }

    @Test
    void positionModeHoldsAgainstGravity() {
        motor.setPIDF(new PIDFGains(0, 0, 0, new FFGains(0, 0, 0, 1.5, GravityType.ELEVATOR)));

        motor.setReference(0, ControlMode.Position);
        step(0.1);

        assertEquals(1.5, motor.getFeedForward(), 1e-9);
    }

    @Test
    void deadBandIsInDutyCycle() {
        motor.setPIDF(new PIDFGains(1, 0, 0));
        motor.setMotorDeadBandDutyCycle(0.05); // 0.6 volts

        motor.setReference(0.5, ControlMode.Position);
        step(1);

        assertEquals(0, motor.getPosition(), 1e-6);
    }

    @Test
    void tuningKeepsTheOtherGains() {
        PIDFGains gains = new PIDFGains(1, 2, 3, feedForward(), 0.5, 4);

        PIDFGains tuned = gains.withPID(new PIDController(10, 20, 30));

        assertEquals(10, tuned.getP());
        assertEquals(20, tuned.getI());
        assertEquals(30, tuned.getD());
        assertEquals(gains.getFGains(), tuned.getFGains());
        assertEquals(0.5, tuned.getTolerance());
        assertEquals(4, tuned.getIZone());
    }

    @Test
    void aProfileStartsFromTheNewEncoderPosition() {
        motor.setPIDF(new PIDFGains(20, 0, 0, feedForward()));
        motor.setProfile(5, 10);

        motor.setMotorEncoderPosition(3);
        assertEquals(3, motor.getPosition(), 1e-9);

        motor.setReference(3, ControlMode.ProfiledPosition);
        for (int i = 0; i < 50; i++) {
            step(0.02);
            assertEquals(3, motor.getPosition(), 0.01, "it is already at the target");
        }

        motor.resetMotorEncoder();
        assertEquals(0, motor.getPosition(), 1e-9);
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

    @Test
    void changingTheControlModeForgetsTheOldIntegral() {
        motor.setPIDF(new PIDFGains(0, 1, 0));
        motor.setReference(20, ControlMode.Velocity);
        step(1);

        motor.setVoltage(0);
        step(3);
        motor.setReference(0, ControlMode.Velocity);
        step(0.1);

        assertEquals(0, motor.getVelocity(), 0.1);
    }

    @Test
    void positionWrappingTakesTheShortWay() {
        motor.setPIDF(new PIDFGains(10, 0, 0.5));
        motor.enablePositionWrapping(-0.5, 0.5);
        motor.setMotorEncoderPosition(0.4);

        motor.setReference(-0.4, ControlMode.Position);
        step(3);

        assertEquals(0.6, motor.getPosition(), 0.05, "0.2 rotations forward, and not 0.8 back");
    }

    @Test
    void maxOutputLimitsTheVoltage() {
        motor.setPIDF(new PIDFGains(100, 0, 0));
        motor.setMaxMinOutput(2, -2);

        motor.setReference(1000, ControlMode.Velocity);
        step(2);

        assertEquals(2 / KV / (2 * Math.PI), motor.getVelocity(), 0.5, "the speed of 2 volts");
    }

    @Test
    void positionStopsAtTheSoftLimit() {
        motor.setPIDF(new PIDFGains(10, 0, 0.5));
        motor.enableSoftLimits(-1, 1);

        motor.setReference(3, ControlMode.Position);
        step(3);

        assertEquals(1, motor.getPosition(), 0.05);
    }

    @Test
    void positionControlPushesAgainstFriction() {
        motor.setPIDF(new PIDFGains(0, 0, 0, new FFGains(0.5, 0)));

        motor.setReference(10, ControlMode.Position);
        step(0.02);
        assertEquals(0.5, motor.getFeedForward(), 1e-9);

        motor.setReference(-10, ControlMode.Position);
        step(0.02);
        assertEquals(-0.5, motor.getFeedForward(), 1e-9);
    }

    // without P, only the feed forward can move the motor
    @Test
    void positionProfileIsFollowedByTheFeedForward() {
        motor.setPIDF(new PIDFGains(0, 0, 0, feedForward()));
        motor.setProfile(5, 10);

        motor.setReference(3, ControlMode.ProfiledPosition);
        step(3);

        assertEquals(3, motor.getPosition(), 0.3);
    }

    // all the motors share one thread
    @Test
    void aCrashInOneMotorDoesNotStopTheOthers() {
        AtomicBoolean isBroken = new AtomicBoolean(false);
        MarinersSimMotor broken = new MarinersSimMotor("Broken Motor", DCMotor.getKrakenX60(1), KV, KA, 1, 1);
        broken.setMeasurements(new MarinersMeasurements(() -> {
            if (isBroken.get()) throw new IllegalStateException("this crash is part of the test");
            return 0;
        }, () -> 0, 1));
        MarinersSimMotor next = new MarinersSimMotor("Next Motor", DCMotor.getKrakenX60(1), KV, KA, 1, 1);

        isBroken.set(true);
        next.setVoltage(2);
        step(2);
        isBroken.set(false); // the motor stays in the shared thread during the other tests

        assertEquals(2 / KV / (2 * Math.PI), next.getVelocity(), 0.5);
    }
}
