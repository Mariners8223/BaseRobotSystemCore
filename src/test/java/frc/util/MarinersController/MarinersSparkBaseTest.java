package frc.util.MarinersController;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.revrobotics.sim.REVPlant;
import com.revrobotics.sim.SparkMaxSim;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.ClosedLoopConfigAccessor;
import frc.SimTest;
import frc.util.MarinersController.MarinersController.ControlMode;
import frc.util.MarinersController.MarinersController.ControllerLocation;
import frc.util.PIDFGains;
import org.junit.jupiter.api.Test;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.Units;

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

    // the Spark counts I and D in milliseconds, and our gains are in seconds
    @Test
    void integralIsPerSecond() {
        MarinersSparkBase motor = heldStill(50, new PIDFGains(0, 1.2, 0)); // 1.2 volts per rotation, every second

        motor.setReference(1, ControlMode.Position);
        step(1);

        assertEquals(0.1, motor.getMotor().getAppliedOutput().get(), 0.01, "1.2 of 12 volts after 1 second");
    }

    @Test
    void derivativeIsPerSecond() {
        MarinersSparkBase motor = new MarinersSparkBase("Test Spark 51", ControllerLocation.MOTOR, 51, true,
                MarinersSparkBase.MotorType.SPARK_MAX, new PIDFGains(0, 0, 1.2)); // volts per rotation per second
        SparkMaxSim sim = new SparkMaxSim((SparkMax) motor.getMotor(), DCMotor.getNeo(1));
        sim.setPlant(REVPlant.none());

        motor.setReference(0, ControlMode.Position);
        for (int i = 1; i <= 25; i++) {
            sim.iterate(Units.RotationsPerSecond.of(2), Units.Rotations.of(2 * 0.02 * i));
            step(0.02);
        }

        assertEquals(-0.2, motor.getMotor().getAppliedOutput().get(), 0.03, "2 rotations per second = 2.4 of 12 volts");
    }

    @Test
    void integralAndDerivativeOfVelocityAreConvertedToo() {
        MarinersSparkBase motor = new MarinersSparkBase("Test Spark 52", ControllerLocation.MOTOR, 52, true,
                MarinersSparkBase.MotorType.SPARK_MAX, new PIDFGains(0, 12, 12), 10);
        ClosedLoopConfigAccessor sent = ((SparkMax) motor.getMotor()).configAccessor.closedLoop;

        // 1 mechanism rotation per second = 600 motor RPM, and 1 second = 1000 milliseconds
        assertEquals(1.0 / 600 / 1000, sent.getI(ClosedLoopSlot.kSlot1), 1e-9);
        assertEquals(1.0 / 600 * 1000, sent.getD(ClosedLoopSlot.kSlot1), 1e-4);
    }

    @Test
    void maxOutputAlsoLimitsVelocityControl() {
        MarinersSparkBase motor = heldStill(53, new PIDFGains(12, 0, 0));
        motor.setMaxMinOutput(3, -3);

        motor.setReference(100, ControlMode.Velocity);
        step(0.4);

        assertEquals(0.25, motor.getMotor().getAppliedOutput().get(), 0.01, "3 of 12 volts");
    }

    // saving blocks the motor for a moment, so it must wait until the robot is disabled
    @Test
    void savesItsSettingsOnceTheRobotIsDisabled() {
        MarinersSparkBase motor = new MarinersSparkBase("Test Spark 54", ControllerLocation.RIO, 54, true,
                MarinersSparkBase.MotorType.SPARK_MAX);
        motor.setMotorInverted(true);
        motor.setCurrentLimits(33, 44);

        step(0.1);
        assertFalse(motor.isConfigSaved(), "the robot is enabled");

        disable();
        step(0.1);
        assertTrue(motor.isConfigSaved());

        SparkMax spark = (SparkMax) motor.getMotor();
        assertTrue(spark.configAccessor.getInverted(), "saving must not change the settings");
        assertEquals(33, spark.configAccessor.getSmartCurrentLimit());
    }

    /** a Spark that can't turn, so the error of its pid stays the same */
    private static MarinersSparkBase heldStill(int canId, PIDFGains gains) {
        MarinersSparkBase motor = new MarinersSparkBase("Test Spark " + canId, ControllerLocation.MOTOR, canId, true,
                MarinersSparkBase.MotorType.SPARK_MAX, gains);
        new SparkMaxSim((SparkMax) motor.getMotor(), DCMotor.getNeo(1)).setPlant(REVPlant.none());
        step(0.2);
        return motor;
    }

    // the simulation of REV doesn't turn a follower the other way, so this only checks what the motor was told
    @Test
    void aFollowerCanTurnTheOtherWay() {
        MarinersSparkBase leader = new MarinersSparkBase("Test Spark 55", ControllerLocation.RIO, 55, true,
                MarinersSparkBase.MotorType.SPARK_MAX);
        MarinersSparkBase follower = new MarinersSparkBase("Test Spark 56", ControllerLocation.RIO, 56, true,
                MarinersSparkBase.MotorType.SPARK_MAX);

        follower.setMotorAsFollower(leader, true);

        SparkMax spark = (SparkMax) follower.getMotor();
        assertEquals(55, spark.configAccessor.getFollowerModeLeaderId());
        assertTrue(spark.configAccessor.getFollowerModeInverted());
    }
}
