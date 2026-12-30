package frc.robot;

import static frc.robot.Constants.FieldConstants.FIELD_LENGTH;
import static frc.robot.Constants.FieldConstants.FIELD_WIDTH;
import static frc.robot.Constants.FieldConstants.fromBlueCorner;
import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

class FieldConstantsTest {
    @Test
    void theOldOriginIsTheCornerOfTheBlueWall() {
        Pose2d corner = fromBlueCorner(0, 0, Rotation2d.ZERO);

        assertEquals(FIELD_LENGTH / 2, corner.getX(), 1e-9);
        assertEquals(FIELD_WIDTH / 2, corner.getY(), 1e-9);
        assertEquals(180, Math.abs(corner.getRotation().getDegrees()), 1e-9);
    }

    @Test
    void theCenterOfTheFieldIsZero() {
        Pose2d center = fromBlueCorner(FIELD_LENGTH / 2, FIELD_WIDTH / 2, Rotation2d.PI);

        assertEquals(0, center.getTranslation().getNorm(), 1e-9);
        assertEquals(0, center.getRotation().getDegrees(), 1e-9);
    }
}
