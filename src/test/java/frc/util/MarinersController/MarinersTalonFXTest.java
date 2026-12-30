package frc.util.MarinersController;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.Slot0Configs;
import frc.SimTest;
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

    private static Slot0Configs gainsOnTheMotor(PIDFGains gains, double gearRatio, int canId) {
        MarinersTalonFX motor =
                new MarinersTalonFX("Test TalonFX " + canId, ControllerLocation.MOTOR, canId, gains, gearRatio);
        Slot0Configs sent = new Slot0Configs();
        assertTrue(motor.getMotor().getConfigurator().refresh(sent).isOK(), "couldn't read the gains back");
        return sent;
    }
}
