package frc.util;

import static org.junit.jupiter.api.Assertions.assertEquals;

import frc.util.MarinersController.MarinersController.GravityType;
import org.junit.jupiter.api.Test;

class FFControllerTest {
    @Test
    void addsAllThePartsUp() {
        FFController ff = new FFController(0.1, 2, 0.5);

        assertEquals(0.1 + 2 * 3 + 0.5 * 4, ff.calculate(3, 4), 1e-9);
        assertEquals(-0.1 - 2 * 3, ff.calculate(-3), 1e-9);
        assertEquals(0, ff.calculate(0), 1e-9);
    }

    @Test
    void gravityDependsOnTheMechanism() {
        FFController elevator = new FFController(0, 0, 0, 1.5, GravityType.ELEVATOR);
        FFController pivot = new FFController(0, 0, 0, 1.5, GravityType.PIVOT);

        assertEquals(1.5, elevator.calculate(0, 0, 0.25), 1e-9);
        assertEquals(1.5, pivot.calculate(0, 0, 0), 1e-9, "0 rotations is horizontal, the most gravity");
        assertEquals(0, pivot.calculate(0, 0, 0.25), 1e-9, "a quarter of a rotation is straight up");
    }
}
