package frc.util.MarinersController;

import com.revrobotics.*;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkExtended;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.config.AbsoluteEncoderConfig;
import com.revrobotics.spark.config.ClosedLoopConfig;
import com.revrobotics.spark.config.ExternalEncoderConfig;
import com.revrobotics.spark.config.SignalsConfig;
import com.revrobotics.spark.config.SparkExtendedConfig;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.trajectory.TrapezoidProfile;
import frc.util.CanConfig;
import frc.util.PIDFGains;

import java.util.function.Function;

/**
 * a class for spark motor controllers (for both spark max and spark flex)
 * this class is used for controlling spark motor controllers
 * this class is a subclass of {@link MarinersController}
 * this does automatic error reporting to the driver station
 * and also built in logging in advantage kit
 * has support for basic output control and PIDF control and profiled control
 */
public class MarinersSparkBase extends MarinersController {

    private static final int APPLIED_OUTPUT_PERIOD_MS = 10;
    private static final int PRIMARY_ENCODER_POSITION_PERIOD_MS = 10;
    private static final int PRIMARY_ENCODER_VELOCITY_PERIOD_MS = 10;
    private static final int BUS_VOLTAGE_PERIOD_MS = 20;
    private static final int OUTPUT_CURRENT_PERIOD_MS = 20;
    private static final int FAULTS_PERIOD_MS = 20;
    private static final int MOTOR_TEMPERATURE_PERIOD_MS = 20;
    private static final int ABSOLUTE_ENCODER_POSITION_PERIOD_MS = 20;
    private static final int ABSOLUTE_ENCODER_VELOCITY_PERIOD_MS = 20;

    /**
     * the type of motor controller
     */
    public enum MotorType {
        SPARK_MAX,
        SPARK_FLEX
    }

    /**
     * the motor controller object
     */
    private final SparkExtended motor;

    /**
     * the configuration for the motor controller
     * used for setting the motor controller's settings
     */
    private final SparkExtendedConfig config;

    /**
     * the type of motor controller
     * used for when setting an external encoder
     */
    private final MotorType type;

    /**
     * if the settings were already saved on the motor (see {@link #update()})
     */
    private boolean isConfigSaved = false;

    public static final double ENERGY_LOSS_WATTS = 1;

    // position and velocity need different gains, because the motor measures velocity in rotations per minute
    private static final ClosedLoopSlot POSITION_SLOT = ClosedLoopSlot.kSlot0;
    private static final ClosedLoopSlot VELOCITY_SLOT = ClosedLoopSlot.kSlot1;

    // the motor counts the time of I and D in milliseconds, and we use seconds
    private static final double MS_PER_SECOND = 1000;

    /**
     * sets the measurements for the motor controller using the built-in encoder
     * @param gearRatio the gear ratio of the motor controller (the value that the measurements will be divided by)
     */
    private void setMeasurements(double gearRatio) {
        RelativeEncoder encoder = motor.getEncoder();

        super.setMeasurements(
                new MarinersMeasurements(
                        () -> encoder.getPosition().get(),
                        () -> encoder.getVelocity().get() / 60,
                        gearRatio
                )
        );
    }

    /**
     * configures the spark base
     * @param sparkBase the spark base to configure
     */
    private void configSparkBase(SparkBase sparkBase) {
        int period = (int) (1000 / RUN_HZ);

        sparkBase.setControlFramePeriodMs(period);

        SignalsConfig signalsConfig = config.signals;

        signalsConfig.appliedOutputPeriodMs(APPLIED_OUTPUT_PERIOD_MS).
                primaryEncoderPositionPeriodMs(PRIMARY_ENCODER_POSITION_PERIOD_MS).
                primaryEncoderVelocityPeriodMs(PRIMARY_ENCODER_VELOCITY_PERIOD_MS).
                busVoltagePeriodMs(BUS_VOLTAGE_PERIOD_MS).
                outputCurrentPeriodMs(OUTPUT_CURRENT_PERIOD_MS).
                faultsPeriodMs(FAULTS_PERIOD_MS).
                motorTemperaturePeriodMs(MOTOR_TEMPERATURE_PERIOD_MS);

        config.voltageCompensation(12);

        REVLibError error = sparkBase.configure(config, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);

        reportError("Error configuring motor", error);
    }

        /**
     * creates a new spark motor controller
     * this will create a motor that can only be controlled by duty cycle or voltage
     * until {@link #setPIDF(PIDFGains)} or {@link #setPIDF(PIDFGains, Function)} is called
     * @param id the id of the motor controller
     * @param isBrushless if the motor is brushless
     * @param type the type of motor controller
     * @param name the name of the motor controller
     */
    public MarinersSparkBase(String name, ControllerLocation location, int id, boolean isBrushless, MotorType type) {
        this(name, location, CanConfig.DEFAULT_PORT, id, isBrushless, type);
    }

    /**
     * creates a new spark motor controller
     * this will create a motor that can only be controlled by duty cycle or voltage
     * until {@link #setPIDF(PIDFGains)} is called
     * @param name the name of the motor controller
     * @param location the location of the motor controller
     * @param canPort the Systemcore CAN port the motor is wired to
     * @param id the id of the motor controller
     * @param isBrushless if the motor is brushless
     * @param type the type of motor controller
     */
    public MarinersSparkBase(String name, ControllerLocation location, CANPort canPort, int id, boolean isBrushless, MotorType type) {
        super(name, location);

        this.type = type;

        config = switch(type){
            case SPARK_MAX -> new SparkMaxConfig();
            case SPARK_FLEX -> new SparkFlexConfig();
        };

        SparkLowLevel.MotorType motorType = isBrushless ? SparkLowLevel.MotorType.kBrushless : SparkLowLevel.MotorType.kBrushed;

        motor = switch (type) {
            case SPARK_MAX ->
                    new SparkMax(canPort, id, motorType);
            case SPARK_FLEX ->
                    new SparkFlex(canPort, id, motorType);
        };

        configSparkBase(motor);

        setMeasurements(1);
    }

    /**
     * creates a new spark motor controller
     * @param id the id of the motor controller
     * @param isBrushless if the motor is brushless
     * @param type the type of motor controller
     * @param gains the PIDF gains for the motor controller
     * @param gearRatio the gear ratio of the motor controller (the value that the measurements will be divided by)
     * @param name the name of the motor controller
     */
    public MarinersSparkBase(String name, ControllerLocation location, int id, boolean isBrushless, MotorType type, PIDFGains gains, double gearRatio) {
        this(name, location, id, isBrushless, type);

        setMeasurements(gearRatio); // before the gains, because they depend on the gear ratio

        super.setPIDF(gains);
    }

    /**
     * creates a new spark motor controller
     * @param name the name of the motor controller
     * @param location the location of the motor controller
     * @param id the id of the motor controller
     * @param isBrushless if the motor is brushless
     * @param type the type of motor controller
     * @param gains the PIDF gains for the motor controller
     */
    public MarinersSparkBase(String name, ControllerLocation location, int id, boolean isBrushless, MotorType type, PIDFGains gains) {
        this(name, location, id, isBrushless, type, gains, 1);
    }

    /**
     * creates a new spark motor controller
     * @param id the id of the motor controller
     * @param isBrushless if the motor is brushless
     * @param type the type of motor controller
     * @param gains the PIDF gains for the motor controller
     * @param profile the trapezoid profile constraints for the motor controller (used for motion profiling)
     * @param gearRatio the gear ratio of the motor controller (the value that the measurements will be divided by)
     * @param name the name of the motor controller
     */
    public MarinersSparkBase(String name, ControllerLocation location, int id, boolean isBrushless, MotorType type, PIDFGains gains, TrapezoidProfile.Constraints profile, double gearRatio) {
        this(name, location, id, isBrushless, type);

        setMeasurements(gearRatio); // before the gains, because they depend on the gear ratio

        super.setPIDF(gains);

        super.setProfile(profile);
    }

    /**
     * creates a new spark motor controller
     * @param id the id of the motor controller
     * @param isBrushless if the motor is brushless
     * @param type the type of motor controller
     * @param gains the PIDF gains for the motor controller
     * @param profile the trapezoid profile constraints for the motor controller (used for motion profiling)
     * @param name the name of the motor controller
     */
    public MarinersSparkBase(String name, ControllerLocation location, int id, boolean isBrushless, MotorType type, PIDFGains gains, TrapezoidProfile.Constraints profile) {
        this(name, location, id, isBrushless, type, gains, profile, 1);
    }

    /**
     * creates a new spark motor controller
     * @param id the id of the motor controller
     * @param isBrushless if the motor is brushless
     * @param type the type of motor controller
     * @param name the name of the motor controller
     * @param gains the PIDF gains for the motor controller
     * @param gearRatio the gear ratio of the motor controller (the value that the measurements will be divided by)
     * @param firstDerivativeLimit the first derivative limit for the motor controller (used for motion profiling)
     * @param secondDerivativeLimit the second derivative limit for the motor controller (used for motion profiling)
     */
    public MarinersSparkBase(String name, ControllerLocation location, int id, boolean isBrushless, MotorType type, PIDFGains gains, double gearRatio, double firstDerivativeLimit, double secondDerivativeLimit) {
        this(name, location, id, isBrushless, type);

        super.setProfile(firstDerivativeLimit, secondDerivativeLimit);

        setMeasurements(gearRatio); // before the gains, because they depend on the gear ratio

        super.setPIDF(gains);
    }

    /**
     * if using a thorough bore encoder use this function instead of {@link #useExternalAbsoluteEncoder(boolean, double, double)}
     * this will have more precise measurements and better overall
     * use this only if you have a thorough bore encoder connected to a spark flex
     * @param inverted if the encoder is inverted (use to set the same direction as the motor)
     * @param zeroOffset the zero offset for the encoder (a value between 0 and 1) that will be removed from the absolute encoder's position
     * @param gearRatio the gear ratio of the motor controller (the value that the measurements will be divided by) (need to add this if using a gear ratio between the encoder and the motor)
     */
    public void useExternalAbsoluteEncoderUsingRelative(boolean inverted, double zeroOffset, double gearRatio){

        if(type != MotorType.SPARK_FLEX){
            throw new IllegalArgumentException("This function is only for spark flex controllers");
        }

        SparkFlex sparkFlex = (SparkFlex)motor;

        RelativeEncoder encoder = sparkFlex.getExternalEncoder();

        AbsoluteEncoder absoluteEncoder = getAbsoluteEncoder(inverted, zeroOffset);

        REVLibError error;

        SparkFlexConfig config = (SparkFlexConfig) this.config;

        ExternalEncoderConfig externalEncoderConfig = config.externalEncoder;

        externalEncoderConfig.inverted(inverted);

        config.signals.externalOrAltEncoderPosition((int) (1000 / RUN_HZ)).
        externalOrAltEncoderVelocity((int) (1000 / RUN_HZ)).
        absoluteEncoderPositionPeriodMs(ABSOLUTE_ENCODER_POSITION_PERIOD_MS).
        absoluteEncoderVelocityPeriodMs(ABSOLUTE_ENCODER_VELOCITY_PERIOD_MS);

        config.closedLoop.feedbackSensor(FeedbackSensor.kAlternateOrExternalEncoder);

        error = motor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);

        reportError("Error configuring motor with external encoder", error);

        encoder.setPosition(absoluteEncoder.getPosition().get());

        super.setMeasurements(
                new MarinersMeasurements(
                        () -> encoder.getPosition().get(),
                        () -> encoder.getVelocity().get() / 60,
                        gearRatio
                )
        );

        if (getPIDF() != null) setPIDFMotor(getPIDF()); // the gains depend on the gear ratio
    }

    /**
     * if using a thorough bore encoder use this function instead of {@link #useExternalAbsoluteEncoder(boolean, double)}
     * this will have more precise measurements and better overall
     * use this only if you have a thorough bore encoder connected to a spark flex
     * @param inverted if the encoder is inverted (use to set the same direction as the motor)
     * @param zeroOffset the zero offset for the encoder (a value between 0 and 1) that will be removed from the absolute encoder's position
     */
    public void useExternalAbsoluteEncoderUsingRelative(boolean inverted, double zeroOffset){
        useExternalAbsoluteEncoderUsingRelative(inverted, zeroOffset, 1);
    }

    /**
     * sets the measurements for the motor controller using an external encoder
     * also works for using the motor's built-in controller
     * if using a spark flex controller and a thorough bore encoder use {@link #useExternalAbsoluteEncoderUsingRelative(boolean, double, double)}
     * @param inverted if the encoder is inverted (use to set the same direction as the motor)
     * @param zeroOffset the zero offset for the encoder (a value between 0 and 1) that will be removed from the absolute encoder's position
     * @param gearRatio the gear ratio of the motor controller (the value that the measurements will be divided by) (need to add this if using a gear ratio between the encoder and the motor)
     */
    public void useExternalAbsoluteEncoder(boolean inverted, double zeroOffset, double gearRatio){
        AbsoluteEncoder encoder = getAbsoluteEncoder(inverted, zeroOffset);

        config.closedLoop.feedbackSensor(FeedbackSensor.kAbsoluteEncoder);

        REVLibError error = motor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);

        reportError("Error configuring motor with absolute encoder", error);

        super.setMeasurements(
                new MarinersMeasurements(
                        () -> encoder.getPosition().get(),
                        gearRatio
                )
        );

        if (getPIDF() != null) setPIDFMotor(getPIDF()); // the gains depend on the gear ratio
    }

    /**
     * sets the measurements for the motor controller using an external encoder
     * also works for using the motor's built-in controller
     * if using a spark flex controller and a thorough bore encoder use {@link #useExternalAbsoluteEncoderUsingRelative(boolean, double)}
     * @param inverted if the encoder is inverted (use to set the same direction as the motor)
     * @param zeroOffset the zero offset for the encoder (a value between 0 and 1) that will be removed from the absolute encoder's position
     */
    public void useExternalAbsoluteEncoder(boolean inverted, double zeroOffset){
        useExternalAbsoluteEncoder(inverted, zeroOffset, 1);
    }

    /**
     * gets the absolute encoder for the motor controller
     * (REVLib 2027 has no conversion factors, the gear ratio is only used in {@link MarinersMeasurements})
     * @param inverted if the encoder is inverted
     * @param zeroOffset the zero offset for the encoder
     * @return the absolute encoder for the motor controller
     */
    private AbsoluteEncoder getAbsoluteEncoder(boolean inverted, double zeroOffset){
        AbsoluteEncoder encoder = motor.getAbsoluteEncoder();

        AbsoluteEncoderConfig encoderConfig = config.absoluteEncoder;

        encoderConfig.inverted(inverted).
        zeroOffset(zeroOffset);

        config.signals.absoluteEncoderPositionPeriodMs((int) (1000 / RUN_HZ))
        .absoluteEncoderVelocityPeriodMs((int) (1000 / RUN_HZ));

        return encoder;
    }

    /**
     * sets the current limits for the motor
     * @param stallCurrentLimit the current limit for the motor when stalled
     * @param freeSpeedCurrentLimit the current limit for the motor when at free speed
     * @param thresholdRPM the rpm that below it the motor will be considered stalled (after that value the current limit will scale until the limit set until free speed)
     * @param thresholdCurrentLimit the current threshold for the motor (above this value the motor will be disabled for a short period of time)
     */
    public void setCurrentLimits(int stallCurrentLimit, int freeSpeedCurrentLimit, int thresholdRPM, int thresholdCurrentLimit) {

        config.smartCurrentLimit(stallCurrentLimit, freeSpeedCurrentLimit, thresholdRPM);

        config.secondaryCurrentLimit(thresholdCurrentLimit);

        REVLibError error = motor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);

        reportError("Error configuring motor current limits", error);

    }

    /**
     * sets the current limits for the motor
     * @param currentLimit the current limit for the motor (the motor will try to stay below this value)
     * @param currentThreshold the current threshold for the motor (above this value the motor will be disabled for a short period of time)
     */
    @Override
    public void setCurrentLimits(int currentLimit, int currentThreshold){

        config.smartCurrentLimit(currentLimit);

        config.secondaryCurrentLimit(currentThreshold);

        REVLibError error = motor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);

        reportError("Error configuring motor current limits", error);

    }


    /**
     * also saves the settings on the motor, the first time the robot is disabled after startup.
     * Without this, a motor that loses power for a moment forgets its inversion, current limits and leader.
     * Saving blocks the motor, so it never happens while enabled, and later changes (like pid tuning) are not saved
     */
    @Override
    public void update() {
        super.update();

        if (isConfigSaved || !RobotState.isDisabled()) return;
        isConfigSaved = true; // also if it fails, because trying again every loop would block the robot

        REVLibError error = motor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters);

        reportError("Error saving motor settings", error);
    }

    /** @return true after the settings were saved on the motor */
    boolean isConfigSaved() {
        return isConfigSaved;
    }

    private void reportError(String message, REVLibError error){
        if(error != REVLibError.kOk) super.reportError(message, error.name());
        else super.clearError(message);
    }

    /**
     * gets the motor object
     * @return the motor object
     */
    public SparkBase getMotor(){
        return motor;
    }

    @Override
    protected void updateInputs(MotorInputs inputs) {
        inputs.currentOutput = motor.getOutputCurrent().get();
        inputs.dutyCycle = motor.getAppliedOutput().get();
        inputs.voltageInput = motor.getBusVoltage().get();
        inputs.voltageOutput = inputs.dutyCycle * inputs.voltageInput;
        inputs.temperature = motor.getMotorTemperature().get();
        inputs.currentDraw = ((inputs.currentOutput * Math.abs(inputs.voltageOutput) + ENERGY_LOSS_WATTS) / inputs.voltageInput);
        inputs.powerOutput = inputs.voltageOutput * inputs.currentOutput;
        inputs.powerDraw = inputs.voltageInput * inputs.currentDraw;

        inputs.currentFaults = motor.getLastError().name();
    }

    @Override
    protected void setMotorFollower(MarinersController master, boolean invert) {
        if(master.getClass() != MarinersSparkBase.class){
            throw new IllegalArgumentException("cannot set a motor as follower to a different kind of motor");
        }

        MarinersSparkBase base = (MarinersSparkBase)master;

        if (base.getMotor().getCanPort() != motor.getCanPort())
            throw new IllegalArgumentException("a follower has to be on the same CAN port as the motor it follows");

        config.follow(base.getMotor(), invert);

        REVLibError error = motor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);

        reportError("Error configuring motor follower", error);

    }


    @Override
    public void setMotorIdleMode(boolean brake){
        IdleMode mode = brake ? IdleMode.kBrake : IdleMode.kCoast;

        config.idleMode(mode);

        REVLibError error = motor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);

        reportError("Error configuring motor idle mode", error);

    }


    @Override
    protected void stopMotorOutput(){
        motor.stopMotor();
    }

    @Override
    protected void setMotorEncoderPositionMotor(double position) {
        motor.getEncoder().setPosition(position * measurements.getGearRatio());
    }

    @Override
    protected void setPIDFMotor(PIDFGains gains) {

        ClosedLoopConfig controller = config.closedLoop;


        double toMotor = 1 / measurements.getGearRatio() / 12;
        double iZone = Double.isFinite(gains.getIZone()) ? gains.getIZone() * measurements.getGearRatio() : 0; // 0 is no limit

        controller.pid(gains.getP() * toMotor, gains.getI() * toMotor / MS_PER_SECOND,
                gains.getD() * toMotor * MS_PER_SECOND, POSITION_SLOT);
        controller.iZone(iZone, POSITION_SLOT);

        // the motor measures velocity in rotations per minute, and we use rotations per second
        toMotor /= 60;
        controller.pid(gains.getP() * toMotor, gains.getI() * toMotor / MS_PER_SECOND,
                gains.getD() * toMotor * MS_PER_SECOND, VELOCITY_SLOT);
        controller.iZone(iZone * 60, VELOCITY_SLOT);

        REVLibError error = motor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);

        reportError("Error configuring motor PID", error);

    }

    @Override
    protected void setMaxMinOutputMotor(double max, double min) {

        ClosedLoopConfig controller = config.closedLoop;

        controller.outputRange(-Math.abs(min) / 12, max / 12, POSITION_SLOT);
        controller.outputRange(-Math.abs(min) / 12, max / 12, VELOCITY_SLOT);

        REVLibError error = motor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);

        reportError("Error configuring motor output range", error);

    }

    @Override
    protected void setMotorDeadBandDutyCycleMotor(double deadBand) {
        reportWarning("Dead band for spark controllers is only available for controllers running on the robot controller");
    }

    @Override
    public void setMotorInverted(boolean inverted) {
        config.inverted(inverted);

        REVLibError error = motor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);

        reportError("Error configuring motor inverted", error);
    }

    @Override
    protected void setOutput(double output, ControlMode controlMode, double feedForward) {
        SparkLowLevel.ControlType controlType = switch (controlMode){
            case Voltage -> SparkLowLevel.ControlType.kVoltage;
            case Position, ProfiledPosition -> SparkLowLevel.ControlType.kPosition;
            case Velocity, ProfiledVelocity -> SparkLowLevel.ControlType.kVelocity;
            default -> SparkLowLevel.ControlType.kDutyCycle;
        };

        boolean isVelocity = controlType == SparkLowLevel.ControlType.kVelocity;

        REVLibError error = motor.getClosedLoopController().setSetpoint(
                isVelocity ? output * 60 : output, // the motor uses rotations per minute
                controlType, isVelocity ? VELOCITY_SLOT : POSITION_SLOT, feedForward);

        reportError("Error setting motor output", error);
    }
}
