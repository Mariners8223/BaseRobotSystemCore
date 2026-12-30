package frc.util.MarinersController;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

class MarinersMeasurementsTest {
    private double position = 0;

    @Test
    void calculatesVelocityAndAccelerationFromThePosition() {
        MarinersMeasurements measurements = new MarinersMeasurements(() -> position, 2);

        measurements.update(0.1);
        assertEquals(0, measurements.getAcceleration(), 1e-9);

        position = 1; // 10 per second, 5 after the gear ratio
        measurements.update(0.1);
        assertEquals(5, measurements.getVelocity(), 1e-9);
        assertEquals(50, measurements.getAcceleration(), 1e-9);

        position = 2; // the same speed
        measurements.update(0.1);
        assertEquals(5, measurements.getVelocity(), 1e-9);
        assertEquals(0, measurements.getAcceleration(), 1e-9);
    }
}
