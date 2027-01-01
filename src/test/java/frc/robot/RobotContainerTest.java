package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.SimTest;
import frc.robot.subsystems.DriveTrain.DriveBase;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.wpilibj.simulation.PS5ControllerSim;

/** Drives the whole robot with a simulated controller, the same way a driver does. */
class RobotContainerTest extends SimTest {
    private DriveBase driveBase;
    private PS5ControllerSim controller;

    @BeforeEach
    void createRobot() {
        driveBase = new RobotContainer().getDriveBase();
        controller = new PS5ControllerSim(0);
    }

    private void moveSticks(double leftX, double leftY, double rightX) {
        controller.setLeftX(leftX);
        controller.setLeftY(leftY);
        controller.setRightX(rightX);
        sendDriverStationData();
    }

    @Test
    void staysStillWhenNobodyDrives() {
        step(2);

        assertEquals(0, driveBase.getPose().getTranslation().getNorm(), 0.01);
    }

    // +X points at the red wall, so it is away from a blue driver
    @Test
    void stickForwardDrivesAwayFromBlueDriver() {
        moveSticks(0, -1, 0);
        step(2);

        assertTrue(driveBase.getPose().getX() > 2, "pose: " + driveBase.getPose());
        assertEquals(0, driveBase.getPose().getY(), 0.1);
    }

    @Test
    void stickForwardDrivesAwayFromRedDriver() {
        setAlliance(AllianceStationID.Red1);
        moveSticks(0, -1, 0);
        step(2);

        assertTrue(driveBase.getPose().getX() < -2, "pose: " + driveBase.getPose());
        assertEquals(0, driveBase.getPose().getY(), 0.1);
    }

    // the alliance is unknown (counts as blue) until the driver station connects
    @Test
    void stickForwardDrivesAwayFromTheDriverAfterTheAllianceChanges() {
        setAlliance(AllianceStationID.Unknown);
        step(0.5);
        setAlliance(AllianceStationID.Red1);
        step(0.1);
        moveSticks(0, -1, 0);
        step(2);

        assertTrue(driveBase.getPose().getX() < -2, "pose: " + driveBase.getPose());
        // the robot really faces away from the driver, so it has to drive to its own front
        assertTrue(driveBase.getChassisSpeeds().vxMetersPerSecond > 1, "speeds: " + driveBase.getChassisSpeeds());
    }

    // a stick never returns to exactly 0
    @Test
    void ignoresAStickThatIsAlmostCentered() {
        moveSticks(0.08, -0.08, 0.08);
        step(2);

        assertEquals(0, driveBase.getPose().getTranslation().getNorm(), 0.01);
        assertEquals(0, driveBase.getHeading().getDegrees(), 0.5);
    }

    @Test
    void smallStickMovementsWork() {
        moveSticks(0, -0.15, 0);
        step(2);

        assertTrue(driveBase.getPose().getX() > 0.1, "pose: " + driveBase.getPose());
    }

    @Test
    void stopsWhenACommandThatDoesNotDriveTakesOver() {
        moveSticks(0, -1, 0);
        step(1);

        CommandScheduler.getInstance().schedule(Commands.idle(driveBase));
        step(1);

        assertEquals(0, driveBase.getVelocity(), 0.05);
    }

    @Test
    void stickLeftDrivesLeft() {
        moveSticks(-1, 0, 0);
        step(2);

        assertTrue(driveBase.getPose().getY() > 1.5, "pose: " + driveBase.getPose());
        assertEquals(0, driveBase.getPose().getX(), 0.2);
    }

    @Test
    void rightStickLeftTurnsLeft() {
        moveSticks(0, 0, -0.2);
        step(0.5);

        assertTrue(driveBase.getHeading().getDegrees() > 10, "heading: " + driveBase.getHeading());
    }

    @Test
    void optionsMakesTheCurrentDirectionForward() {
        moveSticks(0, 0, -0.2);
        step(0.5);
        moveSticks(0, 0, 0);
        step(1);

        controller.setOptionsButton(true);
        sendDriverStationData();
        step(0.1);

        assertEquals(0, driveBase.getHeading().getDegrees(), 1);
    }
}
