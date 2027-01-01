package frc.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import edu.wpi.first.math.controller.PIDController;

class PIDFGainsTest {
    @Test
    void theIntegralWorksWithoutAnIZone() {
        PIDController pid = new PIDFGains(0, 1, 0).createPIDController();

        double first = pid.calculate(0, 1);
        double second = pid.calculate(0, 1);

        assertTrue(second > first, "the output has to grow while the error stays");
    }

    // the gains are copied while tuning, and the motor gets the copy
    @Test
    void changingPIDKeepsTheMotionMagicLimits() {
        PIDFGains gains = new PIDFGains(1, 0, 0, new FFGains(0, 0), new double[]{10, 20, 30});

        PIDFGains tuned = gains.withPID(new PIDController(2, 0, 0));

        assertEquals(2, tuned.getP());
        assertEquals(10, tuned.getMaxVelocity());
        assertEquals(20, tuned.getMaxAcceleration());
        assertEquals(30, tuned.getMaxJerk());
    }
}
