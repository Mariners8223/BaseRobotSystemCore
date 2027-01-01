package frc;

import frc.TestTheTests.Break;
import java.util.List;
import java.util.stream.Stream;

/**
 * The ways {@link TestTheTests} breaks the robot code. Every test needs at least one break that it notices.
 *
 * <p>When a break isn't noticed, the test is too weak: fix the test, and don't look for an easier break.
 * When the robot code changes, the code to find here has to change with it.
 */
final class CodeBreaks {
    private static final String CONTROLLER = "util/MarinersController/MarinersController.java";
    private static final String SIM_MOTOR = "util/MarinersController/MarinersSimMotor.java";
    private static final String SPARK = "util/MarinersController/MarinersSparkBase.java";
    private static final String TALON = "util/MarinersController/MarinersTalonFX.java";
    private static final String DRIVE_BASE = "robot/subsystems/DriveTrain/DriveBase.java";
    private static final String DRIVE_COMMAND = "robot/commands/Drive/DriveCommand.java";
    private static final String VISION = "robot/subsystems/Vision/Vision.java";

    private static final String SIM_MOTOR_TEST = "util.MarinersController.MarinersSimMotorTest#";
    private static final String SPARK_TEST = "util.MarinersController.MarinersSparkBaseTest#";
    private static final String TALON_TEST = "util.MarinersController.MarinersTalonFXTest#";
    private static final String DRIVE_BASE_TEST = "robot.subsystems.DriveTrain.DriveBaseTest#";
    private static final String ROBOT_TEST = "robot.RobotContainerTest#";
    private static final String VISION_TEST = "robot.subsystems.Vision.VisionTest#";

    private static final List<Break> MOTORS = List.of(
            new Break("velocity has no feed forward", CONTROLLER,
                    "case Velocity -> ffController.calculate( setpoint.position, arbitraryFeedForward, measurements.getPosition());",
                    "case Velocity -> 0;",
                    SIM_MOTOR_TEST + "reachesVelocity"),
            new Break("position control measures the velocity", CONTROLLER,
                    "case Position, ProfiledPosition -> measurements.getPosition();",
                    "case Position, ProfiledPosition -> measurements.getVelocity();",
                    SIM_MOTOR_TEST + "reachesPosition"),
            new Break("the profile jumps straight to the goal", CONTROLLER,
                    "sampleAt(dt)", "sampleAt(1000)",
                    SIM_MOTOR_TEST + "profileReachesVelocity"),
            new Break("volts are sent as duty cycle", CONTROLLER,
                    "case Voltage -> this.setpoint.position = Math.clamp(setpoint, maxMinOutput[1], maxMinOutput[0]);",
                    "case Voltage -> this.setpoint.position = setpoint / 12;",
                    SIM_MOTOR_TEST + "voltageMovesTheMotor"),
            new Break("an inverted follower isn't inverted", SIM_MOTOR,
                    "() -> -((MarinersSimMotor) master).motorOutput", "() -> ((MarinersSimMotor) master).motorOutput",
                    SIM_MOTOR_TEST + "followerMovesWithItsLeaderAndIgnoresReferences"),
            new Break("a follower listens to references", CONTROLLER,
                    """
                    if (controlMode.needMotionProfile() && !isMotionMagic)
                                Objects.requireNonNull(profileConstraints, "Profiled control mode requires a profile");

                            try {
                                setpointLock.lock();

                                if (this.controlMode == ControlMode.Follower) return;
                    """.strip(),
                    """
                    if (controlMode.needMotionProfile() && !isMotionMagic)
                                Objects.requireNonNull(profileConstraints, "Profiled control mode requires a profile");

                            try {
                                setpointLock.lock();
                    """.strip(),
                    SIM_MOTOR_TEST + "followerMovesWithItsLeaderAndIgnoresReferences"),
            new Break("a velocity profile speeds up again behind the soft limit", CONTROLLER,
                    "goal = new TrapezoidProfile.State(0, 0);", "",
                    SIM_MOTOR_TEST + "softLimitStopsAVelocityProfile"),
            new Break("the acceleration keeps pushing behind the soft limit", CONTROLLER,
                    "arbitraryFeedForward = 0; // the acceleration also pushes past the limit", "",
                    SIM_MOTOR_TEST + "softLimitAlsoStopsTheAccelerationOfAVelocity"),
            new Break("atSetpoint compares with the profile and not with the goal", CONTROLLER,
                    "controlMode.needMotionProfile() ? goal.position : setpoint.position;", "setpoint.position;",
                    SIM_MOTOR_TEST + "atSetpointComparesWithTheFinalTarget"),
            new Break("position control forgets gravity", "util/FFController.java",
                    "m_lastOutput = staticV + calculateGravity(measuredPosition);", "m_lastOutput = staticV;",
                    SIM_MOTOR_TEST + "positionModeHoldsAgainstGravity"),
            new Break("the dead band is used as volts", CONTROLLER,
                    "Math.abs(deadBand) * 12", "Math.abs(deadBand)",
                    SIM_MOTOR_TEST + "deadBandIsInDutyCycle"),
            new Break("tuning loses the iZone", "util/PIDFGains.java",
                    "        this._iZone,\n        this._Period,", "        0,\n        this._Period,",
                    SIM_MOTOR_TEST + "tuningKeepsTheOtherGains"),
            new Break("a profile starts from the position before the encoder was set", CONTROLLER,
                    "measurements.setCurrentPosition(position);", "",
                    SIM_MOTOR_TEST + "aProfileStartsFromTheNewEncoderPosition"),
            new Break("the old target comes back after disabling", CONTROLLER,
                    "                controlMode = ControlMode.Stopped;\n                stopMotorOutput();",
                    "                stopMotorOutput();",
                    SIM_MOTOR_TEST + "disablingStopsTheMotorUntilANewReference"),
            new Break("the integral of the last control mode stays", CONTROLLER,
                    """
                    pidController.reset(); // forget the old integral
                                this.controlMode = controlMode;
                                this.arbitraryFeedForward = arbitraryFeedForward;
                    """.strip(),
                    """
                    {}
                                this.controlMode = controlMode;
                                this.arbitraryFeedForward = arbitraryFeedForward;
                    """.strip(),
                    SIM_MOTOR_TEST + "changingTheControlModeForgetsTheOldIntegral"),
            new Break("the acceleration isn't divided by the time", "util/MarinersController/MarinersMeasurements.java",
                    "(currentVelocity - lastVelocity) / dt", "currentVelocity - lastVelocity",
                    "util.MarinersController.MarinersMeasurementsTest#calculatesVelocityAndAccelerationFromThePosition"),

            new Break("volts are sent to a Spark as duty cycle", SPARK,
                    "1 / measurements.getGearRatio() / 12", "1 / measurements.getGearRatio()",
                    SPARK_TEST + "convertsGainsToTheUnitsOfTheMotor"),
            new Break("kI of a Spark is 1000 times too strong", SPARK,
                    "gains.getI() * toMotor / MS_PER_SECOND,\n                gains.getD() * toMotor * MS_PER_SECOND, POSITION_SLOT",
                    "gains.getI() * toMotor,\n                gains.getD() * toMotor * MS_PER_SECOND, POSITION_SLOT",
                    SPARK_TEST + "integralIsPerSecond"),
            new Break("kD of a Spark is 1000 times too weak", SPARK,
                    "gains.getD() * toMotor * MS_PER_SECOND, POSITION_SLOT", "gains.getD() * toMotor, POSITION_SLOT",
                    SPARK_TEST + "derivativeIsPerSecond"),
            new Break("the velocity gains of a Spark are not in RPM", SPARK,
                    "toMotor /= 60;", "",
                    SPARK_TEST + "integralAndDerivativeOfVelocityAreConvertedToo"),
            new Break("velocity control of a Spark ignores the max output", SPARK,
                    "controller.outputRange(-Math.abs(min) / 12, max / 12, VELOCITY_SLOT);", "",
                    SPARK_TEST + "maxOutputAlsoLimitsVelocityControl"),
            new Break("a Spark saves its settings while the robot is enabled", SPARK,
                    "if (isConfigSaved || !RobotState.isDisabled()) return;", "if (isConfigSaved) return;",
                    SPARK_TEST + "savesItsSettingsOnceTheRobotIsDisabled"),
            new Break("a Spark never saves its settings", SPARK,
                    "if (isConfigSaved || !RobotState.isDisabled()) return;", "if (true) return;",
                    SPARK_TEST + "savesItsSettingsOnceTheRobotIsDisabled"),

            new Break("the gains of a TalonFX are divided by 12", TALON,
                    "gains.getP() / measurements.getGearRatio()", "gains.getP() / measurements.getGearRatio() / 12",
                    TALON_TEST + "sendsGainsInVoltsPerMotorRotation"),
            new Break("normal velocity control uses Motion Magic", TALON,
                    "velocityRequest.withVelocity(motorOutput)", "motionMagicVelocityRequest.withVelocity(motorOutput)",
                    TALON_TEST + "normalControlDoesNotUseMotionMagic"),
            new Break("Motion Magic gets no jerk limit", TALON,
                    ".withMotionMagicJerk(pidfgains.getMaxJerk())", "",
                    TALON_TEST + "motionMagicWorksWithoutOtherGains"),
            new Break("Motion Magic gets no max velocity, so it never moves", TALON,
                    ".withMotionMagicCruiseVelocity(pidfgains.getMaxVelocity())", "",
                    TALON_TEST + "motionMagicGetsItsMaxVelocity"),
            new Break("Motion Magic uses the gains of normal control", TALON,
                    "new MotionMagicVelocityVoltage(0).withSlot(MOTION_MAGIC_SLOT)", "new MotionMagicVelocityVoltage(0)",
                    TALON_TEST + "motionMagicDoesNotReplaceTheNormalGains"),
            new Break("setting up Motion Magic replaces the normal gains", CONTROLLER,
                    "motionMagicGains = gains;", "motionMagicGains = gains; currentGains = gains;",
                    TALON_TEST + "motionMagicDoesNotReplaceTheNormalGains"),

            new Break("a constructor of the real hardware crashes", "robot/subsystems/DriveTrain/SwerveModules/SwerveModuleIODevBot.java",
                    "DevBotConstants.values()[name.ordinal()]", "DevBotConstants.values()[name.ordinal() + 1]",
                    "robot.RealHardwareTest#everythingOnTheRealRobotCanBeCreated"));

    private static final List<Break> MATH = List.of(
            new Break("the acceleration is missing", "util/FFController.java",
                    " + m_ka * accelerationSetpoint", "",
                    "util.FFControllerTest#addsAllThePartsUp"),
            new Break("a pivot has the most gravity when it points up", "util/FFController.java",
                    "Math.cos(", "Math.sin(",
                    "util.FFControllerTest#gravityDependsOnTheMechanism"),
            new Break("gains without an iZone turn the integral off", "util/PIDFGains.java",
                    """
                    public PIDFGains(double kP, double kI, double kD) {
                          this._kP = kP;
                          this._kI = kI;
                          this._kD = kD;
                          this._ffGains = new FFGains(0,0);
                          this._tolerance = 0;
                          this._iZone = Double.POSITIVE_INFINITY;
                    """.strip(),
                    """
                    public PIDFGains(double kP, double kI, double kD) {
                          this._kP = kP;
                          this._kI = kI;
                          this._kD = kD;
                          this._ffGains = new FFGains(0,0);
                          this._tolerance = 0;
                          this._iZone = 0;
                    """.strip(),
                    "util.PIDFGainsTest#theIntegralWorksWithoutAnIZone"),
            new Break("tuning loses the max jerk", "util/PIDFGains.java",
                    "{this._maxVelocity, this._maxAcceleration, this._maxJerk}", "{this._maxVelocity, this._maxAcceleration, 0}",
                    "util.PIDFGainsTest#changingPIDKeepsTheMotionMagicLimits"),
            new Break("replay ignores the logged pitch", "util/FastGyros/SimGyroIO.java",
                    "return inputs.pitch;", "return 0;",
                    "util.FastGyros.SimGyroIOTest#returnsTheLoggedPitchAndRoll"),
            new Break("replay ignores the logged roll", "util/FastGyros/SimGyroIO.java",
                    "return inputs.roll;", "return 0;",
                    "util.FastGyros.SimGyroIOTest#returnsTheLoggedPitchAndRoll"),
            new Break("the x axis points the old way", "robot/Constants.java",
                    "FIELD_LENGTH / 2 - x", "x - FIELD_LENGTH / 2",
                    "robot.FieldConstantsTest#theOldOriginIsTheCornerOfTheBlueWall"),
            new Break("the rotation isn't converted", "robot/Constants.java",
                    "rotation.plus(Rotation2d.PI)", "rotation",
                    "robot.FieldConstantsTest#theCenterOfTheFieldIsZero"));

    private static final List<Break> DRIVING = List.of(
            new Break("the robot creeps forward without a driver", DRIVE_COMMAND,
                    "new ChassisVelocities(leftX, leftY, rightX)", "new ChassisVelocities(leftX + 0.1, leftY, rightX)",
                    ROBOT_TEST + "staysStillWhenNobodyDrives"),
            new Break("forward and backward are swapped", DRIVE_COMMAND,
                    "-controller.getLeftY()", "controller.getLeftY()",
                    ROBOT_TEST + "stickForwardDrivesAwayFromRedDriver"),
            new Break("blue drives the same way as red", DRIVE_COMMAND,
                    "if(Robot.isBlueAlliance())", "if(false)",
                    ROBOT_TEST + "stickForwardDrivesAwayFromBlueDriver"),
            new Break("the heading doesn't follow a late alliance change", DRIVE_BASE,
                    "if (!isPoseKnown && Robot.isBlueAlliance() != isHeadingForBlue)", "if (false)",
                    ROBOT_TEST + "stickForwardDrivesAwayFromTheDriverAfterTheAllianceChanges"),
            new Break("small stick movements are ignored", DRIVE_COMMAND,
                    "-controller.getLeftY()", "Math.abs(controller.getLeftY()) < 0.2 ? 0 : -controller.getLeftY()",
                    ROBOT_TEST + "smallStickMovementsWork"),
            new Break("the robot keeps driving after the drive command ends", DRIVE_COMMAND,
                    "public void end(boolean interrupted) {\n        driveBase.drive(new ChassisVelocities());",
                    "public void end(boolean interrupted) {",
                    ROBOT_TEST + "stopsWhenACommandThatDoesNotDriveTakesOver"),
            new Break("left and right are swapped", DRIVE_COMMAND,
                    "-controller.getLeftX()", "controller.getLeftX()",
                    ROBOT_TEST + "stickLeftDrivesLeft"),
            new Break("turning is swapped", DRIVE_COMMAND,
                    "-controller.getRightX()", "controller.getRightX()",
                    ROBOT_TEST + "rightStickLeftTurnsLeft"),
            new Break("the Options button does nothing", "robot/RobotContainer.java",
                    "driveController.options().onTrue(driveBase.resetOnlyDirection());", "",
                    ROBOT_TEST + "optionsMakesTheCurrentDirectionForward"),

            new Break("the wheels count 20% too much distance", "robot/subsystems/DriveTrain/SwerveModules/SwerveModule.java",
                    "new SwerveModulePosition(inputs.drivePositionMeters,", "new SwerveModulePosition(inputs.drivePositionMeters * 1.2,",
                    DRIVE_BASE_TEST + "drivesTheRequestedDistance"),
            new Break("the simulated gyro turns the wrong way", "util/FastGyros/SimGyroIO.java",
                    "twist.dtheta + inputs.angle.getRadians()", "inputs.angle.getRadians() - twist.dtheta",
                    DRIVE_BASE_TEST + "turnsTheRequestedAngle"),
            new Break("a reset ignores the rotation", DRIVE_BASE,
                    "resetPosition(gyro.getRotation2d(), currentPositions, newPose)",
                    "resetPosition(gyro.getRotation2d(), currentPositions, new Pose2d(newPose.getTranslation(), Rotation2d.ZERO))",
                    DRIVE_BASE_TEST + "robotRelativeSpeedsFollowTheHeading"),
            new Break("a reset forgets how far the wheels already drove", DRIVE_BASE,
                    "currentPositions[i] = positions[i].copy();", "currentPositions[i] = new SwerveModulePosition();",
                    DRIVE_BASE_TEST + "resetWhileMovingKeepsTheNewPose"),
            new Break("disabling doesn't stop the motors", CONTROLLER,
                    "if (RobotState.isDisabled() && !(this.controlMode == ControlMode.Follower))", "if (false)",
                    DRIVE_BASE_TEST + "disablingStopsTheRobot"),
            new Break("blue starts with the heading of red", DRIVE_BASE,
                    "currentPose.getRotation().plus(Rotation2d.PI)", "currentPose.getRotation()",
                    DRIVE_BASE_TEST + "startsFacingAwayFromTheDriver"),
            new Break("an alliance change turns a pose that was reset", DRIVE_BASE,
                    "setPose(newPose);\n        isPoseKnown = true;", "setPose(newPose);",
                    DRIVE_BASE_TEST + "allianceChangeKeepsAKnownPose"),
            new Break("the Options direction doesn't follow a later alliance change", DRIVE_BASE,
                    "isPoseKnown = false;\n        })", "isPoseKnown = true;\n        })",
                    DRIVE_BASE_TEST + "resetDirectionFollowsALaterAllianceChange"),
            new Break("an alliance change turns a heading that vision corrected", DRIVE_BASE,
                    "if (Double.isFinite(stdDevs.get(2, 0))) isPoseKnown = true;", "",
                    DRIVE_BASE_TEST + "allianceChangeKeepsAHeadingFromVision"));

    private static final List<Break> CAMERAS = List.of(
            new Break("only half of the field counts", VISION,
                    "if (Math.abs(poseX) > VisionConstants.FIELD_LAYOUT.getFieldLength() / 2) return false;",
                    "if (poseX > 0) return false;",
                    VISION_TEST + "acceptsAGoodFrame"),
            new Break("the pose is never confident", VISION,
                    "return poseConfident;", "return false;",
                    VISION_TEST + "acceptsAGoodFrame"),
            new Break("a tilted robot is accepted", VISION,
                    "if (tiltDeg > VisionConstants.maxTiltDeg) return \"Robot Tilted\";", "",
                    VISION_TEST + "rejectsWhileTilted"),
            new Break("spinning to one side is accepted", VISION,
                    "Math.abs(yawRateDegPerSecSupplier.getAsDouble())", "yawRateDegPerSecSupplier.getAsDouble()",
                    VISION_TEST + "rejectsWhileSpinningFastInBothDirections"),
            new Break("a pose outside of the field is accepted", VISION,
                    "if (Math.abs(poseX) > VisionConstants.FIELD_LAYOUT.getFieldLength() / 2) return false;", "",
                    VISION_TEST + "rejectsImpossibleFrames"),
            new Break("a flying robot is accepted", VISION,
                    "return !(Math.abs(poseZ) > VisionConstants.maxHeightDeviation);", "return true;",
                    VISION_TEST + "rejectsImpossibleFrames"),
            new Break("a bad solve is accepted", VISION,
                    "return frame.reprojectionError() <= VisionConstants.maxMultiReprojectionError;", "return true;",
                    VISION_TEST + "rejectsImpossibleFrames"),
            new Break("tags that are too far are accepted", VISION,
                    "distance > 0 && distance <= estimationType.getMaxDistance()", "distance > 0",
                    VISION_TEST + "rejectsImpossibleFrames"),
            new Break("the pose is always confident", VISION,
                    "return poseConfident;", "return true;",
                    VISION_TEST + "rejectsImpossibleFrames"),
            new Break("a single tag changes the heading", VISION,
                    "angularStdDev = Double.POSITIVE_INFINITY;", "",
                    VISION_TEST + "singleTagNeverChangesTheHeading"),
            new Break("a hit doesn't change how much vision is trusted", VISION,
                    "if (odometryUntrusted) linearStdDev *= VisionConstants.odometryUntrustedStdDevFactor;", "",
                    VISION_TEST + "trustsVisionMoreAfterAHit"),
            new Break("a distance of 0 is accepted", VISION,
                    "distance > 0 && distance <= estimationType.getMaxDistance()", "distance <= estimationType.getMaxDistance()",
                    VISION_TEST + "rejectsFramesWithoutARealSolution"),
            new Break("a pose that isn't a number is accepted", VISION,
                    "if (!Double.isFinite(poseX + poseY + poseZ + pose.getRotation().getZ())) return false;", "",
                    VISION_TEST + "rejectsFramesWithoutARealSolution"),
            new Break("a frame without a 3D solution is accepted", VISION,
                    "frame.poseAmbiguity() >= 0 && ", "",
                    VISION_TEST + "rejectsFramesWithoutARealSolution"),
            new Break("old frames are accepted", VISION,
                    "age > VisionConstants.maxFrameAgeSec || ", "",
                    VISION_TEST + "rejectsFramesWithAnImpossibleTime"),
            new Break("frames from the future are accepted", VISION,
                    " || age < -VisionConstants.maxFrameFutureSec", "",
                    VISION_TEST + "rejectsFramesWithAnImpossibleTime"),
            new Break("frames are sent in the order of the cameras", VISION,
                    "measurements.sort(Comparator.comparingDouble(Measurement::timeStamp));", "",
                    VISION_TEST + "sendsTheFramesOfAllCamerasFromOldToNew"));

    /** no test noticed these at first, so each of them got a new test */
    private static final List<Break> FOUND_WITHOUT_A_TEST = List.of(
            new Break("position wrapping does nothing", CONTROLLER,
                    "return MathUtil.inputModulus(setpoint - measurement, -errorBound, errorBound) + measurement;",
                    "return setpoint;",
                    SIM_MOTOR_TEST + "positionWrappingTakesTheShortWay"),
            new Break("the max output is ignored", CONTROLLER,
                    "setOutput(Math.clamp(output, maxMinOutput[1], maxMinOutput[0]), ControlMode.Voltage, 0);",
                    "setOutput(output, ControlMode.Voltage, 0);",
                    SIM_MOTOR_TEST + "maxOutputLimitsTheVoltage"),
            new Break("position control ignores the soft limit", CONTROLLER,
                    "return Math.clamp(setPoint, softLimits[0], softLimits[1]);", "return setPoint;",
                    SIM_MOTOR_TEST + "positionStopsAtTheSoftLimit"),
            new Break("position control has no kS", "util/FFController.java",
                    "Math.max(tolerance, 1e-4) ? 0 : m_ks * Math.signum(error)", "Math.max(tolerance, 1e-4) ? 0 : 0",
                    SIM_MOTOR_TEST + "positionControlPushesAgainstFriction"),
            new Break("a position profile has no feed forward", CONTROLLER,
                    "case ProfiledPosition -> ffController.calculate(setpoint.velocity, (setpoint.velocity - lastProfileVelocity) / dt, measurement);",
                    "case ProfiledPosition -> 0;",
                    SIM_MOTOR_TEST + "positionProfileIsFollowedByTheFeedForward"),
            new Break("a crash in one motor stops the motors after it", "util/MarinersController/ControllerMaster.java",
                    "controller.reportError(\"Controller loop crashed\", e.toString());", "return;",
                    SIM_MOTOR_TEST + "aCrashInOneMotorDoesNotStopTheOthers"),

            new Break("an opposed TalonFX follower turns the same way", TALON,
                    "invert ? MotorAlignmentValue.Opposed : MotorAlignmentValue.Aligned", "MotorAlignmentValue.Aligned",
                    TALON_TEST + "aFollowerCanTurnTheOtherWay"),
            new Break("the direction of a TalonFX is swapped", TALON,
                    "inverted ? InvertedValue.CounterClockwise_Positive : InvertedValue.Clockwise_Positive",
                    "inverted ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive",
                    TALON_TEST + "sendsTheDirection"),
            new Break("the stator current limit is off", TALON,
                    "limit.StatorCurrentLimitEnable = true;", "limit.StatorCurrentLimitEnable = false;",
                    TALON_TEST + "sendsTheCurrentLimits"),
            new Break("a TalonFX doesn't get the max voltage", TALON,
                    "config.Voltage.PeakForwardVoltage = max;", "",
                    TALON_TEST + "sendsTheMaxVoltage"),
            new Break("tuned gains never reach the motor", CONTROLLER,
                    "                setPIDFMotor(newGains);", "",
                    TALON_TEST + "tuningSendsTheNewGains"),
            new Break("tuned Motion Magic gains never reach the motor", CONTROLLER,
                    "                setMotionMagicMotor(newGains);", "",
                    TALON_TEST + "tuningSendsTheNewMotionMagicGains"),
            new Break("Motion Magic ignores the gear ratio", CONTROLLER,
                    "goal.position * measurements.getGearRatio()", "goal.position",
                    TALON_TEST + "motionMagicTargetIsInMotorRotations"),
            new Break("a TalonFX gets no feed forward", TALON,
                    "velocityRequest.withVelocity(motorOutput)\n                        .withFeedForward(feedForward);",
                    "velocityRequest.withVelocity(motorOutput);",
                    TALON_TEST + "velocityIsSentWithItsFeedForward"),
            new Break("Motion Magic is checked with the normal tolerance", CONTROLLER,
                    "motionMagicEnabled && controlMode.needMotionProfile() ? motionMagicGains : currentGains", "currentGains",
                    TALON_TEST + "atSetpointUsesTheToleranceOfMotionMagic"),
            new Break("an inverted Spark follower isn't inverted", SPARK,
                    "config.follow(base.getMotor(), invert);", "config.follow(base.getMotor(), false);",
                    SPARK_TEST + "aFollowerCanTurnTheOtherWay"),

            new Break("a pose behind the side wall is accepted", VISION,
                    "if (Math.abs(poseY) > VisionConstants.FIELD_LAYOUT.getFieldWidth() / 2) return false;", "",
                    VISION_TEST + "rejectsPosesBehindTheSideWall"),
            new Break("the pose stays confident after a hit", VISION,
                    "\n                && lastGoodMultiTagTime > lastOdometryUntrustedTime", "",
                    VISION_TEST + "isNotConfidentAfterAHitUntilTheNextGoodFrame"),
            new Break("Options doesn't replace a known heading", DRIVE_BASE,
                    "            isPoseKnown = false;\n        })", "        })",
                    DRIVE_BASE_TEST + "resetDirectionReplacesAKnownHeading"),
            new Break("a slipping wheel isn't noticed", DRIVE_BASE,
                    "if (collision || skid) lastOdometryUntrustedTime", "if (collision) lastOdometryUntrustedTime",
                    DRIVE_BASE_TEST + "noticesASlippingWheel"),
            new Break("R2 doesn't slow down", DRIVE_COMMAND,
                    "double R2Axis  = 1 - controller.getR2();", "double R2Axis  = 1;",
                    ROBOT_TEST + "r2SlowsDown"),
            new Break("the robot keeps driving after aiming ends", "robot/commands/Drive/AimDriving.java",
                    "public void end(boolean interrupted){\n        driveBase.drive(new ChassisVelocities());",
                    "public void end(boolean interrupted){",
                    "robot.commands.Drive.AimDrivingTest#stopsWhenACommandThatDoesNotDriveTakesOver"));

    static final List<Break> ALL = Stream.of(MOTORS, MATH, DRIVING, CAMERAS, FOUND_WITHOUT_A_TEST)
            .flatMap(List::stream).toList();

    private CodeBreaks() {}
}
