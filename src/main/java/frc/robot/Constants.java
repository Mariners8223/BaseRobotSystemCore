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
    //fix: CHANGE: comment only (the value is the same). This value is in DEGREES.
    // REASON: readyToShoot() used to compare it directly to an angle in RADIANS (see readyToShoot()). If feeding
    // starts too late because the robot can't settle within 2 deg, look at "Shooter/Aim Error deg" and raise it.
    public static final double SHOOTING_ANGLE_TOLERANCE = 2;
    public static class ConstantShootingRanges {
            public static final double MIN_SHOOTING_DISTANCE = 1.8;
            public static final double AUTO_BUMP_SHOOTING_DISTANCE = 3;
            public static final double AUTO_TRENCH_SHOOTING_DISTANCE = 7;
            //fix: CHANGE: new. The distance (meters, hub center to robot center) the MANUAL shot (cross button) is set
            // for. The driver drives to this spot (e.g. bumper against the hub) and aims by hand, so it works even if
            // the pose is wrong.
            // TODO: measure on the real robot: put the bumper against the hub and check "Distance to Hub" on Elastic
            // (when the pose is good). 1.8 = MIN_SHOOTING_DISTANCE, a starting guess.
            public static final double MANUAL_SHOOTING_DISTANCE = 1.8;
    }
    public static class FieldConstants{
        /** the size of the 2026 Rebuilt (Welded) field, in meters */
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

        /** the hub of the blue alliance */
        public static final Pose2d HUB_POSITION = fromBlueCorner(4.611, 4.046, Rotation2d.ZERO);

        /** the robot is in the red alliance zone when its x is SMALLER than this (it was bigger until 2026) */
        public static final double RED_ALLIANCE_ZONE_X = FIELD_LENGTH / 2 - 12;
        /** the robot is in the blue alliance zone when its x is BIGGER than this (it was smaller until 2026) */
        public static final double BLUE_ALLIANCE_ZONE_X = FIELD_LENGTH / 2 - 4;
        public static final double DISTANCE_FROM_TRENCH_TO_CLOSE_HOOD = 0.5;
    }

    /** the names are from the 2026 field drawing (blue wall on the left) */
    public static class TrenchLocations{
        public static final Pose2d upRightTrench = FieldConstants.fromBlueCorner(5.825, 7.341, Rotation2d.ZERO);
        public static final Pose2d upLeftTrench = FieldConstants.fromBlueCorner(3.573, 7.341, Rotation2d.ZERO);
        public static final Pose2d downRightTrench = FieldConstants.fromBlueCorner(5.760, 0.652, Rotation2d.ZERO);
        public static final Pose2d downLeftTrench = FieldConstants.fromBlueCorner(3.560, 0.652, Rotation2d.ZERO);
    }
}
