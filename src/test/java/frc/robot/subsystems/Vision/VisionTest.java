package frc.robot.subsystems.Vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.SimTest;
import frc.robot.subsystems.Vision.VisionConstants.CameraConstants;
import frc.robot.subsystems.Vision.VisionIO.EstimationType;
import frc.robot.subsystems.Vision.VisionIO.VisionFrame;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.Timer;

/** Uses a fake camera to check which frames are allowed to change the pose of the robot. */
class VisionTest extends SimTest {
    private record Measurement(Pose2d pose, double timeStamp, Matrix<N3, N1> stdDevs) {}

    private final List<Measurement> accepted = new ArrayList<>();
    private VisionFrame[] frames = {};
    private VisionFrame[] secondCameraFrames = {};
    private double yawRate = 0;
    private double tilt = 0;
    private double secondsSinceHit = 1000;
    private Vision vision;

    @BeforeEach
    void createVision() {
        vision = new Vision(
                camera -> inputs -> {
                    inputs.isConnected = true;
                    inputs.visionFrames = camera == CameraConstants.FRONT_CAMERA ? frames : secondCameraFrames;
                },
                (pose, timeStamp, stdDevs) -> accepted.add(new Measurement(pose, timeStamp, stdDevs)),
                () -> Pose2d.kZero, () -> yawRate, () -> tilt, () -> secondsSinceHit);
    }

    private static VisionFrame frame(double x, double z, EstimationType type, double reprojectionError,
                                     double distance, int tagCount) {
        return new VisionFrame(tagCount > 0, Timer.getTimestamp(), 0, new Pose3d(x, 1, z, new Rotation3d()),
                0, reprojectionError, type, distance, tagCount);
    }

    private static VisionFrame goodFrame() {
        return frame(2, 0, EstimationType.MULTIPLE_TARGETS, 0.5, 2, 2);
    }

    private static VisionFrame goodFrameAt(double timeStamp) {
        VisionFrame good = goodFrame();
        return new VisionFrame(true, timeStamp, 0, good.robotPose(), 0, good.reprojectionError(),
                good.estimationType(), good.averageTargetDistance(), good.tagCount());
    }

    /** @return how many frames were accepted */
    private int see(VisionFrame... newFrames) {
        accepted.clear();
        frames = newFrames;
        step(0.02);
        return accepted.size();
    }

    @Test
    void acceptsAGoodFrame() {
        assertEquals(1, see(goodFrame()));
        assertEquals(2, accepted.get(0).pose().getX(), 1e-9);
        assertTrue(vision.isPoseConfident());
    }

    @Test
    void rejectsWhileTilted() {
        tilt = 10;
        assertEquals(0, see(goodFrame()));
    }

    @Test
    void rejectsWhileSpinningFastInBothDirections() {
        yawRate = 500;
        assertEquals(0, see(goodFrame()));
        yawRate = -500;
        assertEquals(0, see(goodFrame()));
    }

    @Test
    void rejectsImpossibleFrames() {
        assertEquals(0, see(frame(50, 0, EstimationType.MULTIPLE_TARGETS, 0.5, 2, 2)), "outside of the field");
        assertEquals(0, see(frame(2, 1, EstimationType.MULTIPLE_TARGETS, 0.5, 2, 2)), "flying");
        assertEquals(0, see(frame(2, 0, EstimationType.MULTIPLE_TARGETS, 50, 2, 2)), "bad solve");
        assertEquals(0, see(frame(2, 0, EstimationType.MULTIPLE_TARGETS, 0.5, 20, 2)), "too far");
        assertEquals(0, see(frame(2, 0, EstimationType.MULTIPLE_TARGETS, 0.5, 2, 0)), "no tags");
        assertEquals(0, see(frame(2, 0, null, 0.5, 2, 2)), "no estimation type");
        assertFalse(vision.isPoseConfident());
    }

    // 0,0 is the corner of the blue wall, so a pose on the field is never negative
    @Test
    void knowsWhereTheFieldStartsAndEnds() {
        double length = VisionConstants.FIELD_LAYOUT.getFieldLength();

        assertEquals(1, see(frame(length - 1, 0, EstimationType.MULTIPLE_TARGETS, 0.5, 2, 2)), "near the red wall");
        assertEquals(0, see(frame(length + 1, 0, EstimationType.MULTIPLE_TARGETS, 0.5, 2, 2)), "behind the red wall");
        assertEquals(0, see(frame(-1, 0, EstimationType.MULTIPLE_TARGETS, 0.5, 2, 2)), "behind the blue wall");
    }

    @Test
    void singleTagNeverChangesTheHeading() {
        assertEquals(1, see(frame(2, 0, EstimationType.SINGLE_TARGET, 0, 2, 1)));
        assertEquals(Double.POSITIVE_INFINITY, accepted.get(0).stdDevs().get(2, 0));
    }

    @Test
    void trustsVisionMoreAfterAHit() {
        see(goodFrame());
        double normal = accepted.get(0).stdDevs().get(0, 0);

        secondsSinceHit = 0.1;
        see(goodFrame());

        assertTrue(accepted.get(0).stdDevs().get(0, 0) < normal);
    }

    @Test
    void rejectsFramesWithoutARealSolution() {
        assertEquals(0, see(frame(2, 0, EstimationType.MULTIPLE_TARGETS, 0.5, 0, 2)), "distance of 0");
        assertEquals(0, see(frame(Double.NaN, 0, EstimationType.MULTIPLE_TARGETS, 0.5, 2, 2)), "not a number");

        VisionFrame no3d = new VisionFrame(true, Timer.getTimestamp(), 0, new Pose3d(), -1, 0,
                EstimationType.SINGLE_TARGET, 2, 1);
        assertEquals(0, see(no3d), "an ambiguity of -1 means there is no 3D solution");
    }

    @Test
    void rejectsFramesWithAnImpossibleTime() {
        step(5);
        assertEquals(0, see(goodFrameAt(Timer.getTimestamp() - 3)), "too old");
        assertEquals(0, see(goodFrameAt(Timer.getTimestamp() + 100)), "from the future");
        assertFalse(vision.isPoseConfident());
    }

    // the pose estimator forgets every measurement that is newer than the one it gets
    @Test
    void sendsTheFramesOfAllCamerasFromOldToNew() {
        step(1);
        double now = Timer.getTimestamp();
        secondCameraFrames = new VisionFrame[]{goodFrameAt(now - 0.05)};

        assertEquals(2, see(goodFrameAt(now - 0.02)));
        assertTrue(accepted.get(0).timeStamp() < accepted.get(1).timeStamp());
    }
}
