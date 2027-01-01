package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.SimTest;
import frc.robot.subsystems.DriveTrain.DriveBase;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.simulation.DualSenseControllerSim;

/** Drives the whole robot with a simulated controller, the same way a driver does. */
class RobotContainerTest extends SimTest {
    private DriveBase driveBase;
    private DualSenseControllerSim controller;

    @BeforeEach
    void createRobot() {
        driveBase = new RobotContainer().getDriveBase();
        controller = new DualSenseControllerSim(0);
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

    // +X points at the blue wall, so it is away from a red driver
    @Test
    void stickForwardDrivesAwayFromRedDriver() {
        moveSticks(0, -1, 0);
        step(2);

        assertTrue(driveBase.getPose().getX() > 2, "pose: " + driveBase.getPose());
        assertEquals(0, driveBase.getPose().getY(), 0.1);
    }

    @Test
    void stickForwardDrivesAwayFromBlueDriver() {
        setAlliance(AllianceStationID.BLUE_1);
        moveSticks(0, -1, 0);
        step(2);

        assertTrue(driveBase.getPose().getX() < -2, "pose: " + driveBase.getPose());
        assertEquals(0, driveBase.getPose().getY(), 0.1);
    }

    // the driver station often starts on red, and changes when the field or the driver picks blue
    @Test
    void stickForwardDrivesAwayFromTheDriverAfterTheAllianceChanges() {
        step(0.5);
        setAlliance(AllianceStationID.BLUE_1);
        step(0.1);
        moveSticks(0, -1, 0);
        step(2);

        assertTrue(driveBase.getPose().getX() < -2, "pose: " + driveBase.getPose());
        // the robot really faces away from the driver, so it has to drive to its own front
        assertTrue(driveBase.getChassisSpeeds().vx > 1, "speeds: " + driveBase.getChassisSpeeds());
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

    @Test
    void r2SlowsDown() {
        moveSticks(0, -1, 0);
        step(2);
        double fullSpeed = driveBase.getVelocity();

        controller.setR2(1);
        sendDriverStationData();
        step(2);

        assertEquals(fullSpeed / 2, driveBase.getVelocity(), 0.1);
    }
}
