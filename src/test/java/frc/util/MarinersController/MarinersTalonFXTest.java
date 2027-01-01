package frc.util.MarinersController;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertTrue;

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

    // this is how the test flywheel is set up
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
        assertEquals(0.2, sent.Slot0.kP, 1e-3);
        assertEquals(50, sent.MotionMagic.MotionMagicAcceleration, 1e-3);
        assertEquals(500, sent.MotionMagic.MotionMagicJerk, 1e-3);
    }

    private static Slot0Configs gainsOnTheMotor(PIDFGains gains, double gearRatio, int canId) {
        MarinersTalonFX motor =
                new MarinersTalonFX("Test TalonFX " + canId, ControllerLocation.MOTOR, canId, gains, gearRatio);
        Slot0Configs sent = new Slot0Configs();
        assertTrue(motor.getMotor().getConfigurator().refresh(sent).isOK(), "couldn't read the gains back");
        return sent;
    }
}
