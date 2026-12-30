package frc.util;

import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.wpilib.math.controller.PIDController;

class PIDFGainsTest {
    @Test
    void theIntegralWorksWithoutAnIZone() {
        PIDController pid = new PIDFGains(0, 1, 0).createPIDController();

        double first = pid.calculate(0, 1);
        double second = pid.calculate(0, 1);

        assertTrue(second > first, "the output has to grow while the error stays");
    }
}
