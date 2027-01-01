package frc.robot.subsystems.Vision;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import org.littletonrobotics.junction.AutoLog;


public interface VisionIO {
    VisionFrame[] emptyFrame =
            {new VisionFrame(false, -1, -1, new Pose3d(), 1, 0,
                    EstimationType.SINGLE_TARGET, -1, 0)};

    void update(VisionInputsAutoLogged inputs);

    // Vision gives the field heading to the camera every loop before update(), to solve frames with a single tag.
    // It does nothing by default, so replay doesn't need it.
    default void addHeadingData(double timestampSeconds, Rotation2d fieldHeading) {}


     record VisionFrame(
            boolean hasTarget,
            double timeStamp,
            double latency,
            Pose3d robotPose,
            double poseAmbiguity,
            double reprojectionError,
            EstimationType estimationType,
            double averageTargetDistance,
            int tagCount){}

    enum EstimationType{
        SINGLE_TARGET(VisionConstants.maxDistanceFromTargetSingle),
        MULTIPLE_TARGETS(VisionConstants.maxDistanceFromTargetMulti);

        EstimationType(double maxDistance) {
            this.maxDistance = maxDistance;
        }

        private final double maxDistance;

        public double getMaxDistance() {
            return maxDistance;
        }
    }

    @AutoLog
    class VisionInputs{
        boolean isConnected;
        VisionFrame[] visionFrames = new VisionFrame[0];
        int[] targetIDs = new int[0];
    }

}
