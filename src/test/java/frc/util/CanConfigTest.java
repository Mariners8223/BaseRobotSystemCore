package frc.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;

import frc.SimTest;
import frc.util.MarinersController.MarinersController.ControllerLocation;
import frc.util.MarinersController.MarinersSparkBase;
import frc.util.MarinersController.MarinersTalonFX;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.bus.CANPort;

/** Checks that devices with and without CAN FD can't end up on the same bus. */
class CanConfigTest extends SimTest {
    @Test
    void talonFXUsesTheCanFdPortByDefault() {
        MarinersTalonFX motor = new MarinersTalonFX("Test Default TalonFX", ControllerLocation.MOTOR, 45);

        assertEquals("can_s2", motor.getMotor().getNetwork().getName());
    }

    @Test
    void sparkUsesTheClassicPortByDefault() {
        MarinersSparkBase motor = new MarinersSparkBase("Test Default Spark", ControllerLocation.MOTOR, 46, true,
                MarinersSparkBase.MotorType.SPARK_MAX);

        assertEquals(CANPort.CAN_S4, motor.getMotor().getCanPort());
    }

    @Test
    void sparkIsRejectedOnTheCanFdPort() {
        assertThrows(IllegalArgumentException.class, () -> new MarinersSparkBase("Test Wrong Spark",
                ControllerLocation.MOTOR, CanConfig.CTRE_PORT, 47, true, MarinersSparkBase.MotorType.SPARK_MAX));
    }

    @Test
    void ctreDevicesAreRejectedOnTheClassicPort() {
        assertThrows(IllegalArgumentException.class, () -> new MarinersTalonFX("Test Wrong TalonFX",
                ControllerLocation.MOTOR, CanConfig.CLASSIC_PORT, 48, 1));
        assertThrows(IllegalArgumentException.class, () -> CanConfig.ctreBus(CanConfig.CLASSIC_PORT));
    }
}
