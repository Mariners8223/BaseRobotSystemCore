package frc.robot;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;

import frc.SimTest;
import frc.robot.subsystems.DriveTrain.DriveBaseConstants;
import frc.robot.subsystems.DriveTrain.SwerveModules.SwerveModule.ModuleName;
import frc.robot.subsystems.DriveTrain.SwerveModules.SwerveModuleIODevBot;
import frc.util.FastGyros.PigeonIO;
import org.junit.jupiter.api.Test;

/**
 * Creates the classes that only the real robot uses, in the same order as RobotContainer.
 * An exception in one of them crashes the robot code when it starts, and no other test would notice.
 * Add the IOReal class of every new mechanism here. Keep it one test, because REVLib doesn't allow creating the
 * same Spark twice.
 */
class RealHardwareTest extends SimTest {
    @Test
    void everythingOnTheRealRobotCanBeCreated() {
        assertDoesNotThrow(() -> {
            new PigeonIO(DriveBaseConstants.PIGEON_ID);
            for (ModuleName module : ModuleName.values()) new SwerveModuleIODevBot(module);
        });
        step(0.1);
    }
}
