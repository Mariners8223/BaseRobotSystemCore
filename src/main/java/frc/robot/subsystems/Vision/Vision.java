// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.Vision;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.HashMap;
import java.util.Optional;
import java.util.function.DoubleSupplier;
import java.util.function.Function;
import java.util.function.Supplier;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Constants.RobotType;
import frc.robot.subsystems.Vision.VisionConstants.CameraConstants;


/**
 * Finds the pose of the robot from AprilTags.
 * Vision never resets the pose. It only adds measurements to the pose estimator, and a std dev says how much to trust
 * each one. That way one bad frame can't ruin the pose for the rest of the match, and a wrong heading heals in a few seconds.
 * The pose is only reset at known moments: the start of autonomous and the reset direction button.
 */
public class Vision extends SubsystemBase {
    private final HashMap<VisionCamera, Alert> disconnectedAlerts = new HashMap<>();

    private final VisionCamera[] cameras;

    private final VisionConsumer poseConsumer;


    // the heading is used to solve frames with a single tag, and the yaw rate and tilt to throw out bad frames
    private final Supplier<Pose2d> robotPoseSupplier;
    private final DoubleSupplier yawRateDegPerSecSupplier;
    private final DoubleSupplier tiltDegSupplier;
    // right after a collision or a wheel slip the wheels are wrong, so vision is trusted more (see getStdDevs)
    private final DoubleSupplier secondsSinceOdometryUntrustedSupplier;

    // the capture time of the last accepted multi-tag frame (see updatePoseConfidence)
    private double lastGoodMultiTagTime = Double.NEGATIVE_INFINITY;
    private boolean poseConfident = false;

    /**
     * Creates a new Vision.
     *
     * @param cameraFactory            creates the IO of every camera (not used in replay). It is given from outside so that
     *                                 tests can use a fake camera.
     *                                 With PhotonVision: c -> new VisionIOPhoton(c, VisionConstants.FIELD_LAYOUT)
     * @param poseConsumer             where accepted measurements go (DriveBase::addVisionMeasurement)
     * @param robotPoseSupplier        the fused robot pose (DriveBase::getPose), its heading is used for single-tag solves
     * @param yawRateDegPerSecSupplier the robot yaw rate in deg/s (sign doesn't matter)
     * @param tiltDegSupplier          the robot tilt in degrees, max of |pitch| and |roll|
     * @param secondsSinceOdometryUntrustedSupplier seconds since the last collision / wheel slip (DriveBase::getSecondsSinceOdometryUntrusted)
     */
    public Vision(Function<CameraConstants, VisionIO> cameraFactory,
                  VisionConsumer poseConsumer, Supplier<Pose2d> robotPoseSupplier,
                  DoubleSupplier yawRateDegPerSecSupplier, DoubleSupplier tiltDegSupplier,
                  DoubleSupplier secondsSinceOdometryUntrustedSupplier) {

        int numOfCameras = CameraConstants.values().length;

        cameras = new VisionCamera[numOfCameras];

        CameraConstants[] constants = CameraConstants.values();

        for (int i = 0; i < numOfCameras; i++) {
            if(Constants.ROBOT_TYPE != RobotType.REPLAY) cameras[i] = new VisionCamera(cameraFactory.apply(constants[i]), constants[i].cameraName, constants[i]);
            else cameras[i] = new VisionCamera(constants[i]);

            disconnectedAlerts.put(cameras[i], new Alert(cameras[i].cameraName + " Disconnected", AlertType.kWarning));
        }

        this.poseConsumer = poseConsumer;
        this.robotPoseSupplier = robotPoseSupplier;
        this.yawRateDegPerSecSupplier = yawRateDegPerSecSupplier;
        this.tiltDegSupplier = tiltDegSupplier;
        this.secondsSinceOdometryUntrustedSupplier = secondsSinceOdometryUntrustedSupplier;
    }

    @Override
    public void periodic() {
        ArrayList<Pose3d> allAcceptedPoses = new ArrayList<>();
        ArrayList<Pose3d> allRejectedPoses = new ArrayList<>();

        // the cameras need the newest heading before they read their results
        double now = Timer.getTimestamp();
        var heading = robotPoseSupplier.get().getRotation();

        double yawRate = Math.abs(yawRateDegPerSecSupplier.getAsDouble());
        double tilt = Math.abs(tiltDegSupplier.getAsDouble());
        Logger.recordOutput("Vision/Yaw Rate deg per sec", yawRate);
        Logger.recordOutput("Vision/Tilt deg", tilt);

        boolean odometryUntrusted =
                secondsSinceOdometryUntrustedSupplier.getAsDouble() < VisionConstants.odometryUntrustedTimeSec;
        Logger.recordOutput("Vision/Odometry Untrusted", odometryUntrusted);

        ArrayList<Measurement> measurements = new ArrayList<>();

        for (VisionCamera camera : cameras) {
            camera.camera.addHeadingData(now, heading);
            camera.update();
            camera.log();

            SmartDashboard.putBoolean(camera.cameraName + " is connected", camera.inputs.isConnected);
            disconnectedAlerts.get(camera).set(!camera.inputs.isConnected);

            // For logging purposes
            ArrayList<Pose3d> acceptedPoses = new ArrayList<>();
            ArrayList<Pose3d> rejectedPoses = new ArrayList<>();
            ArrayList<Translation3d> targetLocations = new ArrayList<>();
            ArrayList<String> rejectionReasons = new ArrayList<>();

            for(int i = 0; i < camera.inputs.targetIDs.length; i++){
                Optional<Pose3d> targetPose = VisionConstants.FIELD_LAYOUT.getTagPose(camera.inputs.targetIDs[i]);

                targetPose.ifPresent(pose3d -> targetLocations.add(pose3d.getTranslation()));
            }

            Logger.recordOutput("Vision/" + camera.cameraName + "/Target Locations", targetLocations.toArray(new Translation3d[0]));

            for (VisionIO.VisionFrame frame : camera.inputs.visionFrames) {
                if (!frame.hasTarget() || frame.tagCount() <= 0) continue;

                String reason = getRejectionReason(frame, now, yawRate, tilt);

                if (reason != null) {
                    rejectedPoses.add(frame.robotPose());
                    rejectionReasons.add(reason);
                    continue;
                }


                var stdDevs = getStdDevs(frame.averageTargetDistance(), frame.tagCount(), frame.estimationType(), camera,
                        odometryUntrusted);

                measurements.add(new Measurement(frame.robotPose().toPose2d(), frame.timeStamp(), stdDevs));

                acceptedPoses.add(frame.robotPose());
                if (frame.estimationType() == VisionIO.EstimationType.MULTIPLE_TARGETS && frame.tagCount() >= 2)
                    lastGoodMultiTagTime = Math.max(lastGoodMultiTagTime, frame.timeStamp());
                Logger.recordOutput("Vision/" + camera.cameraName + "/Last Std Devs", stdDevs.getData());
                Logger.recordOutput("Vision/" + camera.cameraName + "/Last Reprojection Error", frame.reprojectionError());
            }

            allAcceptedPoses.addAll(acceptedPoses);
            allRejectedPoses.addAll(rejectedPoses);

            Logger.recordOutput("Vision/" + camera.cameraName + "/Accepted Poses", acceptedPoses.toArray(new Pose3d[0]));
            Logger.recordOutput("Vision/" + camera.cameraName + "/Rejected Poses", rejectedPoses.toArray(new Pose3d[0]));
            Logger.recordOutput("Vision/" + camera.cameraName + "/Rejected Reason", rejectionReasons.toArray(new String[0]));
        }
        // from old to new, because the pose estimator forgets every measurement that is newer than the one it gets
        measurements.sort(Comparator.comparingDouble(Measurement::timeStamp));
        for (Measurement measurement : measurements)
            poseConsumer.accept(measurement.pose(), measurement.timeStamp(), measurement.stdDevs());

        Logger.recordOutput("Vision/All Accepted", allAcceptedPoses.toArray(new Pose3d[0]));
        Logger.recordOutput("Vision/All Rejected", allRejectedPoses.toArray(new Pose3d[0]));

        updatePoseConfidence(now);
    }

    /**
     * Decides if we can trust the pose enough to aim by it (Orbit 1690 idea).
     * Confident = a good multi-tag frame was accepted in the last poseConfidentTimeSec seconds,
     * AND no collision / wheel slip happened after that frame (a hit after the frame makes the pose wrong again).
     */
    private void updatePoseConfidence(double now) {
        double lastOdometryUntrustedTime = now - secondsSinceOdometryUntrustedSupplier.getAsDouble();
        double secondsSinceGoodMultiTag = now - lastGoodMultiTagTime;

        poseConfident = secondsSinceGoodMultiTag < VisionConstants.poseConfidentTimeSec
                && lastGoodMultiTagTime > lastOdometryUntrustedTime;

        Logger.recordOutput("Vision/Pose Confident", poseConfident);
        Logger.recordOutput("Vision/Seconds Since Good Multi-Tag", Math.min(secondsSinceGoodMultiTag, 999));
    }

    /**
     * Check this before automatic actions that depend on the pose.
     *
     * @return true if the pose is good enough to aim by it
     */
    public boolean isPoseConfident() {
        return poseConfident;
    }

    /**
     * All the rejection checks in one place, in order from cheapest to most expensive.
     * Note: there is deliberately NO "too far from the current pose" check. That kind of check is what locks
     * a robot out for good once its pose is wrong. 254 / 6328 scale the std devs instead.
     *
     * @return null if the frame is good, otherwise a short reason for the log
     */
    private String getRejectionReason(VisionIO.VisionFrame frame, double now, double yawRateDegPerSec, double tiltDeg) {
        if (frame.estimationType() == null) return "No Estimation Type";

        double age = now - frame.timeStamp();
        if (age > VisionConstants.maxFrameAgeSec || age < -VisionConstants.maxFrameFutureSec) return "Impossible Time";

        // motion blur / timestamp error while spinning fast (Limelight MegaTag2 rule)
        if (yawRateDegPerSec > VisionConstants.maxYawRateDegPerSec) return "Spinning Too Fast";

        // robotToCamera assumes the robot is flat. When it tilts, the camera is tilted and the pose is shifted.
        if (tiltDeg > VisionConstants.maxTiltDeg) return "Robot Tilted";

        if (!checkPoseLocation(frame.robotPose(), frame.estimationType())) return "Invalid Location";

        if (!checkSolveQuality(frame)) return frame.estimationType() == VisionIO.EstimationType.MULTIPLE_TARGETS
                ? "High Reprojection Error" : "High Ambiguity";

        if (!checkDistance(frame.averageTargetDistance(), frame.estimationType())) return "Distance from Tag";

        return null;
    }

    /**
     * If the pose is in a valid location.
     * The pose is valid if it is within the field
     * and the height of the robot is in tolerance
     *
     * @param pose the calculated pose
     * @param estimationType the type of estimation used
     * @return whether the pose is in a valid location
     */
    private boolean checkPoseLocation(Pose3d pose, VisionIO.EstimationType estimationType) {
        double poseX = pose.getX();
        double poseY = pose.getY();
        double poseZ = pose.getZ();

        // a pose that isn't a number would break the pose estimator for the rest of the match
        if (!Double.isFinite(poseX + poseY + poseZ + pose.getRotation().getZ())) return false;

        // 0,0 is the corner of the blue wall
        if (poseX < 0 || poseX > VisionConstants.FIELD_LAYOUT.getFieldLength()) return false;
        if (poseY < 0 || poseY > VisionConstants.FIELD_LAYOUT.getFieldWidth()) return false;

        // a frame with a single tag always has z = 0, so its height means nothing
        if (estimationType == VisionIO.EstimationType.MULTIPLE_TARGETS)
            return !(Math.abs(poseZ) > VisionConstants.maxHeightDeviation);
        return true;
    }

    /**
     * Multi-tag frames are checked by reprojection error (pixels), because their ambiguity is always 0.
     * Single-tag frames are checked by ambiguity.
     *
     * @param frame the frame to check
     * @return whether the solve quality is within acceptable bounds
     */
    private boolean checkSolveQuality(VisionIO.VisionFrame frame) {
        if (frame.estimationType() == VisionIO.EstimationType.MULTIPLE_TARGETS) {
            return frame.reprojectionError() <= VisionConstants.maxMultiReprojectionError;
        }
        // -1 means that the camera has no 3D solution
        return frame.poseAmbiguity() >= 0 && frame.poseAmbiguity() <= VisionConstants.maxSingleAmbiguity;
    }

    private boolean checkDistance(double distance, VisionIO.EstimationType estimationType){
        if (estimationType == null) {
            return false;
        }
        // a distance of 0 would give a std dev of 0, which means trusting the camera completely
        return distance > 0 && distance <= estimationType.getMaxDistance();
    }

    /**
     * calculates the standard deviations for the pose based on the average distance to the tags
     * (same shape as the AdvantageKit / 6328 template: factor * distance^2 / tagCount)
     *
     * @param averageTagDistance the average distance to the tags
     * @param tagCount           the number of tags used in the solve
     * @param estimationType     the type of estimation used
     * @param camera             the camera (for its per-camera factors)
     * @param odometryUntrusted  true right after a collision / wheel slip (x/y is then trusted more)
     * @return the standard deviations for the pose
     */
    private Matrix<N3, N1> getStdDevs(double averageTagDistance, int tagCount, VisionIO.EstimationType estimationType,
                                      VisionCamera camera, boolean odometryUntrusted) {
        // Calculate standard deviations
        double stdDevFactor =
                Math.pow(averageTagDistance, 2.0) / tagCount;

        double linearStdDev = camera.constants.XYstdFactor * stdDevFactor;
        double angularStdDev = camera.constants.thetaStdFactor * stdDevFactor;
        if (estimationType == VisionIO.EstimationType.MULTIPLE_TARGETS) {
            linearStdDev *= VisionConstants.multiTagStdDevFactor;
            angularStdDev *= VisionConstants.multiTagStdDevFactor;
        } else {
            // a frame with a single tag is solved with the heading we gave it, so it can't teach us anything about the heading
            angularStdDev = Double.POSITIVE_INFINITY;
        }

        // The heading stays the same, because the gyro still measures turning correctly during a hit.
        if (odometryUntrusted) linearStdDev *= VisionConstants.odometryUntrustedStdDevFactor;

        return VecBuilder.fill(linearStdDev, linearStdDev, angularStdDev);
    }



    @FunctionalInterface
    public interface VisionConsumer {
        void accept(Pose2d pose, double timeStamp, Matrix<N3, N1> stdDevs);
    }


    private record Measurement(Pose2d pose, double timeStamp, Matrix<N3, N1> stdDevs) {}


    private static class VisionCamera {
        private final VisionIO camera;
        private final String cameraName;
        private final VisionInputsAutoLogged inputs;
        private final CameraConstants constants;

        public VisionCamera(VisionIO camera, String cameraName, CameraConstants constants) {
            this.camera = camera;
            this.cameraName = cameraName;
            this.inputs = new VisionInputsAutoLogged();
            this.constants = constants;
        }

        /**
         * replay constructor (the IO does nothing, the inputs come from the log)
         */
        public VisionCamera(CameraConstants constants){
            this(new VisionIO() {
                @Override
                public void update(VisionInputsAutoLogged inputs) {
                }
            }, constants.cameraName, constants);
        }

        public void update() {
            camera.update(inputs);
        }

        public void log() {
            Logger.processInputs("Camera/" + cameraName, inputs);
        }
    }
}
