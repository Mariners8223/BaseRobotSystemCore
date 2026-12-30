package frc.util.MarinersController;

import static org.junit.jupiter.api.Assertions.assertEquals;

import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.ClosedLoopConfigAccessor;
import frc.SimTest;
import frc.util.MarinersController.MarinersController.ControllerLocation;
import frc.util.PIDFGains;
import org.junit.jupiter.api.Test;

/** Checks the gains that are sent to a Spark when the controller runs on the motor. */
class MarinersSparkBaseTest extends SimTest {
    @Test
    void convertsGainsToTheUnitsOfTheMotor() {
        double gearRatio = 10;
        MarinersSparkBase motor = new MarinersSparkBase("Test Spark", ControllerLocation.MOTOR, 40, true,
                MarinersSparkBase.MotorType.SPARK_MAX, new PIDFGains(12, 0, 0, null, 0, 0.05), gearRatio);
        SparkMax spark = (SparkMax) motor.getMotor();
        ClosedLoopConfigAccessor sent = spark.configAccessor.closedLoop;

        // 1 mechanism rotation of error = 10 motor rotations = 12 volts = full power
        assertEquals(0.1, sent.getP(ClosedLoopSlot.kSlot0), 1e-6);
        assertEquals(0.5, sent.getIZone(ClosedLoopSlot.kSlot0), 1e-6);
        // 1 mechanism rotation per second of error = 600 motor RPM = full power
        assertEquals(1.0 / 600, sent.getP(ClosedLoopSlot.kSlot1), 1e-6);
    }
}
