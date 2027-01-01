package frc.robot.subsystems.DriveTrain;

import static org.junit.jupiter.api.Assertions.assertEquals;

import frc.SimTest;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.wpilibj.Timer;

class DriveBaseTest extends SimTest {
    private DriveBase driveBase;

    @BeforeEach
    void createDriveBase() {
        driveBase = new DriveBase();
    }

    /** drives at robot relative speeds until another command takes over */
    private void drive(double vx, double vy, double omega) {
        CommandScheduler.getInstance().schedule(
                Commands.run(() -> driveBase.drive(new ChassisSpeeds(vx, vy, omega)), driveBase));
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

        driveBase.reset(new Pose2d(5, -2, Rotation2d.kZero));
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
        assertEquals(0, driveBase.getHeading().getDegrees(), 0.1, "blue looks at the red wall, +X");

        setAlliance(AllianceStationID.Red1);
        step(0.1);
        assertEquals(180, Math.abs(driveBase.getHeading().getDegrees()), 0.1, "red looks at the blue wall, -X");
    }

    @Test
    void allianceChangeKeepsAKnownPose() {
        step(0.1);
        driveBase.reset(new Pose2d(1, 2, Rotation2d.fromDegrees(30)));

        setAlliance(AllianceStationID.Red1);
        step(0.1);

        assertEquals(30, driveBase.getHeading().getDegrees(), 0.1);
    }

    @Test
    void resetDirectionFollowsALaterAllianceChange() {
        setAlliance(AllianceStationID.Unknown);
        step(0.1);
        CommandScheduler.getInstance().schedule(driveBase.resetOnlyDirection());
        step(0.1);

        setAlliance(AllianceStationID.Red1);
        step(0.1);

        assertEquals(180, Math.abs(driveBase.getHeading().getDegrees()), 0.1);
    }

    @Test
    void allianceChangeKeepsAHeadingFromVision() {
        step(1);
        driveBase.addVisionMeasurement(new Pose2d(1, 2, Rotation2d.fromDegrees(30)), Timer.getTimestamp() - 0.02,
                VecBuilder.fill(0.001, 0.001, 0.001));
        step(0.1);
        double heading = driveBase.getHeading().getDegrees();

        setAlliance(AllianceStationID.Red1);
        step(0.1);

        assertEquals(heading, driveBase.getHeading().getDegrees(), 0.1);
    }
}
