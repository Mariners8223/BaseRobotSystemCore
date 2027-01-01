package frc.util.MarinersController;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.wpilib.math.controller.PIDController;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import frc.SimTest;
import frc.util.FFGains;
import frc.util.MarinersController.MarinersController.ControlMode;
import frc.util.MarinersController.MarinersController.ControllerLocation;
import frc.util.PIDFGains;
import org.junit.jupiter.api.Test;

/** Checks the gains that are sent to a TalonFX when the controller runs on the motor. */
class MarinersTalonFXTest extends SimTest {
    @Test
    void sendsGainsInVoltsPerMotorRotation() {
        double gearRatio = 10;
        Slot0Configs sent = gainsOnTheMotor(new PIDFGains(12, 6, 3), gearRatio, 41);

        // 1 mechanism rotation of error = 10 motor rotations = 12 volts
        assertEquals(1.2, sent.kP, 1e-3);
        assertEquals(0.6, sent.kI, 1e-3);
        assertEquals(0.3, sent.kD, 1e-3);
    }

    // Motion Magic without limits doesn't move, so a motor that wasn't set up for it must never get it
    @Test
    void normalControlDoesNotUseMotionMagic() {
        MarinersTalonFX motor =
                new MarinersTalonFX("Test TalonFX 42", ControllerLocation.MOTOR, 42, new PIDFGains(1, 0, 0), 2);

        motor.setReference(5, ControlMode.Velocity);
        step(0.1);
        VelocityVoltage velocity = assertInstanceOf(VelocityVoltage.class, motor.getMotor().getAppliedControl());
        assertEquals(10, velocity.Velocity, 1e-9, "motor rotations = mechanism rotations * gear ratio");

        motor.setReference(3, ControlMode.Position);
        step(0.1);
        PositionVoltage position = assertInstanceOf(PositionVoltage.class, motor.getMotor().getAppliedControl());
        assertEquals(6, position.Position, 1e-9);
    }

    // Motion Magic has its own gains, so setPIDF isn't needed
    @Test
    void motionMagicWorksWithoutOtherGains() {
        MarinersTalonFX motor = new MarinersTalonFX("Test TalonFX 43", ControllerLocation.RIO, 43);
        motor.setMotionMagic(new PIDFGains(0.2, 0, 0, new FFGains(0.3, 0.1), new double[]{0, 50, 500}));

        motor.setReference(15, ControlMode.ProfiledVelocity);
        step(0.1);

        MotionMagicVelocityVoltage request =
                assertInstanceOf(MotionMagicVelocityVoltage.class, motor.getMotor().getAppliedControl());
        assertEquals(15, request.Velocity, 1e-9);

        TalonFXConfiguration sent = new TalonFXConfiguration();
        assertTrue(motor.getMotor().getConfigurator().refresh(sent).isOK(), "couldn't read the config back");
        assertEquals(0.2, sent.Slot1.kP, 1e-3);
        assertEquals(50, sent.MotionMagic.MotionMagicAcceleration, 1e-3);
        assertEquals(500, sent.MotionMagic.MotionMagicJerk, 1e-3);
    }

    // without a cruise velocity, Motion Magic accepts a position and never moves
    @Test
    void motionMagicGetsItsMaxVelocity() {
        MarinersTalonFX motor = new MarinersTalonFX("Test TalonFX 44", ControllerLocation.RIO, 44);
        motor.setMotionMagic(new PIDFGains(2, 0, 0, new FFGains(0, 0.1), new double[]{20, 50, 500}));

        TalonFXConfiguration sent = new TalonFXConfiguration();
        assertTrue(motor.getMotor().getConfigurator().refresh(sent).isOK(), "couldn't read the config back");
        assertEquals(20, sent.MotionMagic.MotionMagicCruiseVelocity, 1e-3);
    }

    @Test
    void motionMagicDoesNotReplaceTheNormalGains() {
        MarinersTalonFX motor = new MarinersTalonFX("Test TalonFX 45", ControllerLocation.MOTOR, 45,
                new PIDFGains(12, 0, 0, new FFGains(0.25, 0.12)), 10);
        motor.setMotionMagic(new PIDFGains(0.2, 0, 0, new FFGains(0.3, 0.1), new double[]{20, 50, 500}));

        TalonFXConfiguration sent = new TalonFXConfiguration();
        assertTrue(motor.getMotor().getConfigurator().refresh(sent).isOK(), "couldn't read the config back");
        assertEquals(1.2, sent.Slot0.kP, 1e-3);
        assertEquals(0, sent.Slot0.kV, 1e-3, "the feed forward is sent with every target, so here it would count twice");
        assertEquals(12, motor.getPIDF().getP(), 1e-9);

        motor.setReference(1, ControlMode.Velocity);
        step(0.1);
        assertEquals(0, assertInstanceOf(VelocityVoltage.class, motor.getMotor().getAppliedControl()).Slot);

        motor.setReference(1, ControlMode.ProfiledVelocity);
        step(0.1);
        assertEquals(1, assertInstanceOf(MotionMagicVelocityVoltage.class, motor.getMotor().getAppliedControl()).Slot);
    }

    private static Slot0Configs gainsOnTheMotor(PIDFGains gains, double gearRatio, int canId) {
        MarinersTalonFX motor =
                new MarinersTalonFX("Test TalonFX " + canId, ControllerLocation.MOTOR, canId, gains, gearRatio);
        Slot0Configs sent = new Slot0Configs();
        assertTrue(motor.getMotor().getConfigurator().refresh(sent).isOK(), "couldn't read the gains back");
        return sent;
    }

    @Test
    void aFollowerCanTurnTheOtherWay() {
        MarinersTalonFX leader = new MarinersTalonFX("Test TalonFX 46", ControllerLocation.RIO, 46);
        MarinersTalonFX opposed = new MarinersTalonFX("Test TalonFX 47", ControllerLocation.RIO, 47);
        MarinersTalonFX aligned = new MarinersTalonFX("Test TalonFX 48", ControllerLocation.RIO, 48);

        opposed.setMotorAsFollower(leader, true);
        aligned.setMotorAsFollower(leader, false);

        Follower request = assertInstanceOf(Follower.class, opposed.getMotor().getAppliedControl());
        assertEquals(46, request.LeaderID);
        assertEquals(MotorAlignmentValue.Opposed, request.MotorAlignment);
        assertEquals(MotorAlignmentValue.Aligned,
                assertInstanceOf(Follower.class, aligned.getMotor().getAppliedControl()).MotorAlignment);
    }

    // inverted means that counter-clockwise is positive, see DevBotConstants
    @Test
    void sendsTheDirection() {
        MarinersTalonFX motor = new MarinersTalonFX("Test TalonFX 49", ControllerLocation.RIO, 49);

        motor.setMotorInverted(true);
        assertEquals(InvertedValue.CounterClockwise_Positive, configOnTheMotor(motor).MotorOutput.Inverted);

        motor.setMotorInverted(false);
        assertEquals(InvertedValue.Clockwise_Positive, configOnTheMotor(motor).MotorOutput.Inverted);
    }

    @Test
    void sendsTheCurrentLimits() {
        MarinersTalonFX motor = new MarinersTalonFX("Test TalonFX 51", ControllerLocation.RIO, 51);

        motor.setCurrentLimits(33, 22);

        CurrentLimitsConfigs sent = configOnTheMotor(motor).CurrentLimits;
        assertTrue(sent.StatorCurrentLimitEnable);
        assertEquals(33, sent.StatorCurrentLimit, 0.5);
        assertTrue(sent.SupplyCurrentLimitEnable);
        assertEquals(22, sent.SupplyCurrentLimit, 0.5);
    }

    @Test
    void sendsTheMaxVoltage() {
        MarinersTalonFX motor = new MarinersTalonFX("Test TalonFX 52", ControllerLocation.MOTOR, 52);

        motor.setMaxMinOutput(6, -3);

        TalonFXConfiguration sent = configOnTheMotor(motor);
        assertEquals(6, sent.Voltage.PeakForwardVoltage, 0.05);
        assertEquals(-3, sent.Voltage.PeakReverseVoltage, 0.05);
    }

    @Test
    void tuningSendsTheNewGains() {
        TunedGains gains = new TunedGains(1);
        MarinersTalonFX motor = new MarinersTalonFX("Test TalonFX 53", ControllerLocation.MOTOR, 53, gains);

        motor.startPIDTuning();
        gains.tuner.setP(2);
        step(0.1);
        motor.stopPIDTuning();

        assertEquals(2, configOnTheMotor(motor).Slot0.kP, 1e-3);
    }

    @Test
    void tuningSendsTheNewMotionMagicGains() {
        TunedGains gains = new TunedGains(1);
        MarinersTalonFX motor = new MarinersTalonFX("Test TalonFX 54", ControllerLocation.RIO, 54);
        motor.setMotionMagic(gains);

        motor.startPIDTuning();
        gains.tuner.setP(2);
        step(0.1);
        motor.stopPIDTuning();

        assertEquals(2, configOnTheMotor(motor).Slot1.kP, 1e-3);
    }

    @Test
    void motionMagicTargetIsInMotorRotations() {
        MarinersTalonFX motor =
                new MarinersTalonFX("Test TalonFX 55", ControllerLocation.MOTOR, 55, new PIDFGains(1, 0, 0), 10);
        motor.setMotionMagic(new PIDFGains(1, 0, 0, new FFGains(0, 0), new double[]{20, 50, 500}));

        motor.setReference(3, ControlMode.ProfiledVelocity);
        step(0.1);

        assertEquals(30, assertInstanceOf(
                MotionMagicVelocityVoltage.class, motor.getMotor().getAppliedControl()).Velocity, 1e-9);
    }

    @Test
    void velocityIsSentWithItsFeedForward() {
        MarinersTalonFX motor = new MarinersTalonFX("Test TalonFX 56", ControllerLocation.MOTOR, 56,
                new PIDFGains(1, 0, 0, new FFGains(0.25, 0.5)));

        motor.setReference(4, ControlMode.Velocity);
        step(0.1);

        assertEquals(0.25 + 0.5 * 4,
                assertInstanceOf(VelocityVoltage.class, motor.getMotor().getAppliedControl()).FeedForward, 1e-9);
    }

    @Test
    void atSetpointUsesTheToleranceOfMotionMagic() {
        MarinersTalonFX motor = new MarinersTalonFX("Test TalonFX 57", ControllerLocation.RIO, 57,
                new PIDFGains(1, 0, 0, new FFGains(0, 0), 0.5, 0));
        motor.setMotionMagic(new PIDFGains(1, 0, 0, new FFGains(0, 0), 5, 0, 0.01, new double[]{20, 50, 500}));

        // the simulated motor has nothing that moves it, so its velocity stays 0
        motor.setReference(3, ControlMode.ProfiledVelocity);
        assertTrue(motor.atSetpoint(), "3 is inside of the Motion Magic tolerance of 5");

        motor.setReference(3, ControlMode.Velocity);
        assertFalse(motor.atSetpoint(), "3 is outside of the normal tolerance of 0.5");
    }

    /** gains that keep the controller that the dashboard changes while tuning */
    private static class TunedGains extends PIDFGains {
        private PIDController tuner;

        TunedGains(double kP) {
            super(kP, 0, 0, new FFGains(0, 0), new double[]{20, 50, 500});
        }

        @Override
        public PIDController createPIDController(double period) {
            tuner = super.createPIDController(period);
            return tuner;
        }
    }

    private static TalonFXConfiguration configOnTheMotor(MarinersTalonFX motor) {
        TalonFXConfiguration sent = new TalonFXConfiguration();
        assertTrue(motor.getMotor().getConfigurator().refresh(sent).isOK(), "couldn't read the config back");
        return sent;
    }
}
