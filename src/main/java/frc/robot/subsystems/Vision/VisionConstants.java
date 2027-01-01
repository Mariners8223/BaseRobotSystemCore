package frc.robot.subsystems.Vision;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.util.Units;

public class VisionConstants {


    // This, the layout on the PhotonVision coprocessor and the field at the event must all match (Welded or AndyMark).
    // A mismatch shifts every multi-tag pose.
    // Update every season, together with the field size in Constants.FieldConstants.
    public static final AprilTagFieldLayout FIELD_LAYOUT = AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded);

    /** max |z| of a multi-tag robot pose in meters (the robot is on the floor, so a large z means a bad solve) */
    public static final double maxHeightDeviation = 0.1;

    // The quality of a multi-tag solve, in pixels. 4 is lenient on purpose: check "Last Reprojection Error" in the logs and lower it.
    public static final double maxMultiReprojectionError = 4.0;

    // Only throws out really bad detections, such as a half-covered tag (same value as the AdvantageKit template).
    public static final double maxSingleAmbiguity = 0.3;

    // In meters. The std devs already grow with distance^2, so far frames are also trusted less.
    public static final double maxDistanceFromTargetSingle = 3.0;
    public static final double maxDistanceFromTargetMulti = 5.0;

    // Frames older than this (seconds) are ignored. The pose estimator only remembers the last 1.5 seconds.
    public static final double maxFrameAgeSec = 1.5;

    // Frames from the future mean that the clocks of the camera and the robot aren't synced. Small errors are fine (seconds).
    public static final double maxFrameFutureSec = 0.1;

    // Vision is ignored while spinning faster than this (deg/s), because of motion blur and timestamp errors.
    public static final double maxYawRateDegPerSec = 360;

    // Vision is ignored while the robot is tilted more than this (deg), because the camera positions assume a flat robot.
    public static final double maxTiltDeg = 5;

    // A heading jump bigger than this between two loops is a pose reset, so older headings can't be used to solve frames.
    public static final double headingResetJumpDeg = 30;

    // Multiplier for multi-tag std devs (x/y and theta).
    public static final double multiTagStdDevFactor = 0.5;

    // The x/y std dev is multiplied by this right after a collision or a wheel slip (0.3 = trust vision about 3x more).
    // The heading isn't changed, because the gyro still measures turning correctly during a hit.
    public static final double odometryUntrustedStdDevFactor = 0.3;

    // How long (seconds) vision is trusted more after the last collision or slip.
    public static final double odometryUntrustedTimeSec = 1.0;

    // The pose is "confident" if a multi-tag frame was accepted in the last this-many seconds, with no collision or slip since.
    // TUNE: raise it if "Vision/Pose Confident" goes false too often during normal driving.
    public static final double poseConfidentTimeSec = 5.0;

    public enum CameraConstants{
        FRONT_CAMERA("Front Camera",
            new Transform3d(
                0.11143, 0.221, 0.52,
                //0.13,0.32,0.52,
                //0,7,16
                new Rotation3d(Units.degreesToRadians(0), Units.degreesToRadians(-8), Units.degreesToRadians(-10))),
                // multi-tag frames correct the heading slowly
                0.2, 0.3),

       // The comment below says this camera points backwards, but its yaw is 0 (forward). If it points backwards, the yaw must be 180.
       // To check: compare "Vision/Right Camera/Accepted Poses" with "Vision/Front Camera/Accepted Poses" in AdvantageScope.
       POINTING_OUT_CAMERA("Right Camera", //this camera will be placed on the side of the shooter, pointing backwards
           new Transform3d(
               0.23554, -0.26835, 0.47246,
               new Rotation3d(Units.degreesToRadians(0), Units.degreesToRadians(-10), Units.degreesToRadians(0))), // TODO verify yaw (0 vs 180)
               0.2, 0.3);

        public final String cameraName;
        public final double XYstdFactor;
        public final double thetaStdFactor;

        public final Transform3d robotToCamera;

        CameraConstants(String name, Transform3d robotToCamera, double xySTD, double thetaSTD){
            this.cameraName = name;
            this.robotToCamera = robotToCamera;
            this.XYstdFactor = xySTD;
            this.thetaStdFactor = thetaSTD;
        }

        @Override
        public String toString(){
            return cameraName;
        }
    }

}
