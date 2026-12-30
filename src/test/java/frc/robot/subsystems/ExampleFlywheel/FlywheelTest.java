package frc.robot.subsystems.ExampleFlywheel;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.SimTest;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.sysid.SysIdRoutine.Direction;

class FlywheelTest extends SimTest {
    private Flywheel flywheel;

    @BeforeEach
    void createFlywheel() {
        flywheel = new Flywheel();
    }

    @Test
    void reachesTheSpeedAndStopsWhenTheCommandEnds() {
        Command spin = flywheel.spinAt(50);

        CommandScheduler.getInstance().schedule(spin);
        step(0.1);
        assertFalse(flywheel.isReady(), "it can't be ready right after starting");
        step(2);
        assertEquals(50, flywheel.getVelocity(), 1);
        assertTrue(flywheel.isReady());

        CommandScheduler.getInstance().cancel(spin);
        step(2);
        assertEquals(0, flywheel.getVelocity(), 0.5);
        assertFalse(flywheel.isReady());
    }

    @Test
    void sysIdMovesTheMotor() {
        CommandScheduler.getInstance().schedule(flywheel.sysIdDynamic(Direction.REVERSE));
        step(1);

        assertTrue(flywheel.getVelocity() < -10, "velocity: " + flywheel.getVelocity());
    }
}
