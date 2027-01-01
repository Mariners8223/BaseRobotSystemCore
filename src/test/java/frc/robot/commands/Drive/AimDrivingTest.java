package frc.robot.commands.Drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.SimTest;
import frc.robot.subsystems.DriveTrain.DriveBase;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.CommandDualSenseController;
import org.wpilib.simulation.DualSenseControllerSim;

class AimDrivingTest extends SimTest {
    @Test
    void stopsWhenACommandThatDoesNotDriveTakesOver() {
        DriveBase driveBase = new DriveBase();
        AimDriving aim = new AimDriving(driveBase, new CommandDualSenseController(0), () -> 0);
        new DualSenseControllerSim(0).setLeftY(-1);
        sendDriverStationData();

        CommandScheduler.getInstance().schedule(aim);
        step(1);
        assertTrue(driveBase.getVelocity() > 1, "it has to drive first");

        CommandScheduler.getInstance().schedule(Commands.idle(driveBase));
        step(1);

        assertEquals(0, driveBase.getVelocity(), 0.05);
    }
}
