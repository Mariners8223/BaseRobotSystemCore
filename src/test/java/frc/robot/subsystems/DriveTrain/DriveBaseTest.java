package frc.robot.subsystems.DriveTrain;

import static org.junit.jupiter.api.Assertions.assertEquals;

import frc.SimTest;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

class DriveBaseTest extends SimTest {
    private DriveBase driveBase;

    @BeforeEach
    void createDriveBase() {
        driveBase = new DriveBase();
    }

    /** drives at robot relative speeds until another command takes over */
    private void drive(double vx, double vy, double omega) {
        CommandScheduler.getInstance().schedule(
                Commands.run(() -> driveBase.drive(new ChassisVelocities(vx, vy, omega)), driveBase));
    }

    @Test
    void drivesTheRequestedDistance() {
        drive(1, 0, 0);
        step(2);

        assertEquals(1, driveBase.getVelocity(), 0.05);
        assertEquals(2, driveBase.getPose().getX(), 0.15);
        assertEquals(0, driveBase.getPose().getY(), 0.05);
    }

    @Test
    void turnsTheRequestedAngle() {
        drive(0, 0, 1);
        step(1);

        assertEquals(1, driveBase.getHeading().getRadians(), 0.25);
    }

    @Test
    void robotRelativeSpeedsFollowTheHeading() {
        step(0.1);
        driveBase.reset(new Pose2d(0, 0, Rotation2d.fromDegrees(90)));

        drive(1, 0, 0);
        step(2);

        assertEquals(0, driveBase.getPose().getX(), 0.05);
        assertEquals(2, driveBase.getPose().getY(), 0.15);
    }

    @Test
    void resetWhileMovingKeepsTheNewPose() {
        drive(1, 0, 0);
        step(1);

        driveBase.reset(new Pose2d(5, -2, Rotation2d.ZERO));
        step(0.1);

        assertEquals(5.1, driveBase.getPose().getX(), 0.05);
        assertEquals(-2, driveBase.getPose().getY(), 0.02);
    }

    @Test
    void disablingStopsTheRobot() {
        drive(1, 0, 0);
        step(1);

        disable();
        step(3);

        assertEquals(0, driveBase.getVelocity(), 0.05);
    }

    @Test
    void startsFacingAwayFromTheDriver() {
        step(0.1);
        assertEquals(0, driveBase.getHeading().getDegrees(), 0.1, "red looks at the blue wall, +X");

        setAlliance(AllianceStationID.BLUE_1);
        DriveBase blue = new DriveBase();
        step(0.1);
        assertEquals(180, Math.abs(blue.getHeading().getDegrees()), 0.1, "blue looks at the red wall, -X");
    }
}
