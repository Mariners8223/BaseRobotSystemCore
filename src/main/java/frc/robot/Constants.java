// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.units.Measure;
import org.wpilib.units.Unit;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants. This class should not be used for any other purpose. All constants should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {
    public enum RobotType {
        COMPETITION,
        DEVELOPMENT,
        REPLAY
    }
    public static final RobotType ROBOT_TYPE = RobotType.DEVELOPMENT;

    public static <U extends Unit> boolean epsilonEquals(Measure<U> unit1, Measure<U> unit2, Measure<U> tolerance){
        return Math.abs(unit1.baseUnitMagnitude() - unit2.baseUnitMagnitude()) <= tolerance.baseUnitMagnitude();
    }
    public static class FieldConstants{
        /** the size of the field, in meters. Update every season (these are the 2026 values) */
        public static final double FIELD_LENGTH = 16.541;
        public static final double FIELD_WIDTH = 8.069;

        /**
         * Since 2027, 0,0 is the center of the field, +X points at the blue wall and +Y is to the left of it.
         * Until 2026, 0,0 was the corner of the blue wall and +X pointed at the red wall.
         *
         * @param x the x of the pose in the coordinates of 2026
         * @param y the y of the pose in the coordinates of 2026
         * @param rotation the rotation of the pose in the coordinates of 2026
         * @return the same place on the field, in the coordinates of 2027
         */
        public static Pose2d fromBlueCorner(double x, double y, Rotation2d rotation) {
            return new Pose2d(FIELD_LENGTH / 2 - x, FIELD_WIDTH / 2 - y, rotation.plus(Rotation2d.PI));
        }

    }

}
