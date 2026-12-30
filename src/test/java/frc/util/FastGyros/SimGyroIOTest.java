package frc.util.FastGyros;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisVelocities;

class SimGyroIOTest {
    /** log replay uses this class too, and fills the inputs from the log */
    @Test
    void returnsTheLoggedPitchAndRoll() {
        SimGyroIO gyro = new SimGyroIO(Twist2d::new, ChassisVelocities::new);
        gyro.inputs.pitch = 12;
        gyro.inputs.roll = -7;

        assertEquals(12, gyro.getPitch());
        assertEquals(-7, gyro.getRoll());
    }
}
