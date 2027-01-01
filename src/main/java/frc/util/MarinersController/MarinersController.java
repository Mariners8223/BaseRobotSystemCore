package frc.util.MarinersController;

import org.wpilib.math.util.MathUtil;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.util.Alert;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.trajectory.TrapezoidProfileSample;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.tunable.Tunables;
import frc.util.FFController;
import frc.util.FFGains;
import frc.util.PIDFGains;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.Logger;

import java.util.Map;
import java.util.Objects;
import java.util.concurrent.ConcurrentHashMap;
import java.util.concurrent.locks.ReentrantLock;

/**
 * A class to control a motor controller
 * this holds the pid controller, feed forward, and profile of the controller
 * this class is used to interface with the motor controller
 * you can run a pid controller on the robot controller (Systemcore) or the motor controller
 * you can also add a motion profile to the controller
 * also you can add a feed forward to the controller that is based on the measurement (or static)
 * this class is abstract and is meant to be extended for specific motor controllers
 *
 * @see MarinersMeasurements
 * @see PIDController
 * @see TrapezoidProfile
 * @see FFController
 */
public abstract class MarinersController {

    /**
     * available control modes for the controller
     */
    public enum ControlMode {
        /**
         * the controller is stopped (that means no output is sent to the motor) (depends on the idle mode of the motor)
         */
        Stopped,

        /**
         * the motor will follow every output another motor does
         */
        Follower,

        /**
         * the controller is running in duty cycle control mode
         * the output is between -1 and 1 (where -1 is full reverse and 1 is full forward)
         */
        DutyCycle,

        /**
         * the controller is running in voltage control mode
         * the output is in volts
         * the max and min is dependent on the battery voltage
         */
        Voltage,

        /**
         * the controller is running in position control mode
         * the output is in position units (default is rotation)
         */
        Position,

        /**
         * the controller is running in velocity control mode
         * the output is in velocity units (default is rotation per second)
         */
        Velocity,

        /**
         * the controller is running in profiled position control mode
         * that means there is a motion profile set for the controller
         * the output is in position units (default is rotation)
         */
        ProfiledPosition,

        /**
         * the controller is running in profiled velocity control mode
         * that means there is a motion profile set for the controller
         * the output is in velocity units (default is rotation per second)
         */
        ProfiledVelocity;

        /**
         * checks if the control mode uses a pid controller
         *
         * @return true if the control mode needs pid gains
         */
        public boolean needPID() {
            return this != DutyCycle && this != Voltage && this != Stopped && this != Follower;
        }

        /**
         * checks if the control mode uses a motion profile
         *
         * @return true if the control mode is ProfiledPosition or ProfiledVelocity
         */
        public boolean needMotionProfile() {
            return this == ProfiledPosition || this == ProfiledVelocity;
        }

        /**
         * checks if the control mode controls the position
         *
         * @return true if the control mode is Position or ProfiledPosition
         */
        public boolean isPositionControl() {
            return this == Position || this == ProfiledPosition;
        }

        /**
         * checks if the control mode controls the velocity
         *
         * @return true if the control mode is Velocity or ProfiledVelocity
         */
        public boolean isVelocityControl() {
            return this == Velocity || this == ProfiledVelocity;
        }
    }

    /**
     * the location of the controller where it is running
     * this effects the speed of the thread of the motor
     * and also can effect the amount of can bus traffic
     */
    public enum ControllerLocation {
        /**
         * the controller is running on the robot controller (Systemcore)
         * that means the pid is calculated on the robot controller and the output is sent to the motor controller
         * (more can bus traffic)
         */
        RIO,

        /**
         * the controller is running on the motor controller
         * that means the pid is calculated on the motor controller, and the output is sent to the motor,
         * but also there is a motion profile on the robot controller that can be used
         * (less can bus traffic)
         */
        MOTOR
    }

    /** The type of gravity compensation used by the feedforward controller.
    */
    public enum GravityType {
        /**
        * No gravity compensation is applied.
        */
        NONE,

        /**
        * Gravity compensation for an elevator.
        * The gravity compensation is constant regardless of position.
        */
        ELEVATOR,

        /**
        * Gravity compensation for an pivot.
        * The gravity compensation changes based on the pivot's angle.
        */
        PIVOT
    }
    
    /**
     * The inputs of the controller that are logged
     * (position, velocity, and acceleration are after gear ratio)
     */
    @AutoLog
    public static class BaseControllerInputs {
        public double position = 0;
        public double velocity = 0;
        public double acceleration = 0;
        public String controlMode = "Stopped";
        public double setpoint = 0;
        public double goal = 0;
        public double temperature = 0;
        public double currentDraw = 0;
        public double currentOutput = 0;
        public double voltageOutput = 0;
        public double voltageInput = 0;
        public double powerDraw = 0;
        public double powerOutput = 0;
        public double dutyCycle = 0;
        public String currentFaults = "";
    }

    /**
     * The inputs that are read from the motor controller itself
     * (filled by the motor extending this class)
     */
    protected static class MotorInputs {
        protected double temperature = 0;
        protected double currentDraw = 0;
        protected double currentOutput = 0;
        protected double voltageOutput = 0;
        protected double voltageInput = 0;
        protected double powerDraw = 0;
        protected double powerOutput = 0;
        protected double dutyCycle = 0;
        protected String currentFaults = "";

        /**
         * copies the motor inputs to the logged inputs of the controller
         *
         * @param inputs the logged inputs to fill
         */
        protected void fillInputs(BaseControllerInputsAutoLogged inputs) {
            inputs.temperature = temperature;
            inputs.currentDraw = currentDraw;
            inputs.currentOutput = currentOutput;
            inputs.voltageOutput = voltageOutput;
            inputs.voltageInput = voltageInput;
            inputs.powerDraw = powerDraw;
            inputs.powerOutput = powerOutput;
            inputs.dutyCycle = dutyCycle;
            inputs.currentFaults = currentFaults;
        }
    }

    /**
     * The measurements of the system (position, velocity, acceleration)
     */
    protected volatile MarinersMeasurements measurements = new MarinersMeasurements(() -> 0.0, 1);

    /**
     * The frequency that the controller runs at
     */
    public final double RUN_HZ;

    /**
     * The PID controller used for the controller
     */
    private volatile PIDController pidController;

    /**
    * The FF controller used for the controller
    */
    private volatile FFController ffController;

    /**
     * The feed forward variable used for calculating the output
     */
    private volatile double feedForward = 0;

    /**
     * The constraints of the profile used for the controller
     */
    private volatile TrapezoidProfile.Constraints profileConstraints;

    /**
     * The maximum and minimum output of the controller in volts
     */
    private volatile double[] maxMinOutput = {12, -12};

    /**
     * The lock for the setpoint of the controller
     * this is used to prevent the setpoint from being changed while the controller is running
     * (locks when setpoint, goal, or control mode is being changed or used)
     */
    private final ReentrantLock setpointLock = new ReentrantLock();

    /**
     * The control mode of the controller
     */
    protected ControlMode controlMode = ControlMode.Stopped;

    /**
     * The setpoint of the controller
     */
    private TrapezoidProfile.State setpoint = new TrapezoidProfile.State();

    /**
     * The goal of the controller
     */
    private TrapezoidProfile.State goal = new TrapezoidProfile.State();

    /**
     * The inputs of the controller
     */
    private final BaseControllerInputsAutoLogged inputs = new BaseControllerInputsAutoLogged();

    /**
     * The inputs of the motor controller (filled by the motor extending this class) (fills the inputs with the controller)
     */
    private final MotorInputs motorInputs = new MotorInputs();

    /**
     * the position wrapping min max
     * if the controller is in position control mode and the position is outside of this range,
     * the controller will wrap the position to be within this range
     * the array should be the minimum value first then the maximum
     * units are the units of the measurements
     */
    private volatile Double[] wrappingMinMax;

    /**
     * the soft limits of the controller,
     * the first value is the minimum value and the second value is the maximum value
     * units are the units of the measurements
     */
    private volatile Double[] softLimits;

    /**
     * The deadband of the motor in voltage
     * if the motor output is less than this value, the motor will not put out any power
     */
    private volatile double motorVoltageDeadBand = 0.0;

    /**
     * motor name
     */
    public final String name;

    /**
     * the location of the controller where it is running
     */
    protected final ControllerLocation location;

    /**
     * if the pid tuning is running
     */
    private volatile boolean isRunningPIDTuning = false;

    /**
     * if motion magic is enabled
     * when enabled, the profiled control modes run the motion profile on the motor controller instead of on the Systemcore
     * (can only be undone by restarting the code)
     */
    private volatile boolean motionMagicEnabled = false;

    /**
     * the current pid gains (used for pid tuning)
     */
    private volatile PIDFGains currentGains;

    /**
     * the gains of motion magic (null until {@link #setMotionMagic(PIDFGains)} is called)
     * separate from currentGains, because they are in motor rotations and the normal control modes don't use them
     */
    private volatile PIDFGains motionMagicGains;

    /**
     * only holds the P, I and D of motion magic while tuning, the motor controller does the calculation
     */
    private volatile PIDController motionMagicTuner;

    /**
     * the arbitrary feed forward used for using a feed forward that is set by the reference
     */
    private double arbitraryFeedForward = 0;

    /**
     * runs the controller
     */
    public void runController() {
        double dt = 1 / RUN_HZ;

        measurements.update(dt);

        if (isRunningPIDTuning && location == ControllerLocation.MOTOR && pidController != null) {
            PIDFGains newGains = currentGains.withPID(pidController);
            if (!newGains.equals(currentGains)) {
                setPIDFMotor(newGains);
                currentGains = newGains;
            }
        }
        if (isRunningPIDTuning && motionMagicEnabled) {
            PIDFGains newGains = motionMagicGains.withPID(motionMagicTuner);
            if (!newGains.equals(motionMagicGains)) {
                setMotionMagicMotor(newGains);
                motionMagicGains = newGains;
            }
        }
        double output;
        ControlMode controlMode;

        try {
            setpointLock.lock();

            controlMode = this.controlMode;

            if (controlMode == ControlMode.Follower || controlMode == ControlMode.Stopped) {
                return;
            }

            if(!controlMode.isPositionControl() && softLimits != null){
                double position = measurements.getPosition();
                boolean canGoUp = position < softLimits[1];
                boolean canGoDown = position > softLimits[0];

                if((setpoint.position > 0 && !canGoUp) || (setpoint.position < 0 && !canGoDown)){
                    setpoint = new TrapezoidProfile.State(0, 0);
                    arbitraryFeedForward = 0; // the acceleration also pushes past the limit
                }
                // without this, a velocity profile speeds up again in the next loop
                if(controlMode == ControlMode.ProfiledVelocity &&
                        ((goal.position > 0 && !canGoUp) || (goal.position < 0 && !canGoDown))){
                    goal = new TrapezoidProfile.State(0, 0);
                }
            } 
            else{
                setpoint.position = checkSoftLimitForPosition(setpoint.position);

                if(controlMode == ControlMode.ProfiledPosition){
                    goal.position = checkSoftLimitForPosition(goal.position);
                }
            }

            if (!controlMode.needPID()) {
                setOutput(setpoint.position, controlMode, 0);
                return;
            }

            double measurement = switch (controlMode) {
                case Position, ProfiledPosition -> measurements.getPosition();
                case Velocity, ProfiledVelocity -> measurements.getVelocity();
                default -> 0;
            };
            
            if (motionMagicEnabled && controlMode.needMotionProfile()) {
                setMotionMagicOutput(controlMode, goal.position * measurements.getGearRatio());
                return;
            }

            //check if needed to wrap the position
            if (wrappingMinMax != null && controlMode.isPositionControl()) {
                setpoint.position = calculatePositionWrapping(measurement, setpoint.position);

                if (controlMode == ControlMode.ProfiledPosition)
                    goal.position = calculatePositionWrapping(measurement, goal.position);
            }
            // save the velocity BEFORE the profile changes it (needed to calculate acceleration)
            double lastProfileVelocity = setpoint.velocity;

            //calculate the motion profile
            if (controlMode.needMotionProfile()) {
                TrapezoidProfileSample next = TrapezoidProfile.generate(profileConstraints, setpoint, goal).sampleAt(dt);
                setpoint = new TrapezoidProfile.State(next.position, next.velocity);
            }
        
            //calculate the feed forward
            if (ffController != null) {
                    feedForward = switch (controlMode) {
                    // go to a position, no planned speed → kS to beat friction and kG to hold against gravity
                    case Position -> ffController.calculateStatic(setpoint.position - measurement, currentGains.getTolerance(), measurement);

                    // go to a position smoothly → v from the profile, a = change in v per loop
                    case ProfiledPosition -> ffController.calculate(setpoint.velocity, (setpoint.velocity - lastProfileVelocity) / dt, measurement);

                    // drive at a speed → v is stored in setpoint.position, a comes from the caller
                    case Velocity -> ffController.calculate( setpoint.position, arbitraryFeedForward, measurements.getPosition());

                    // speed up smoothly → everything one level up: position = v, velocity = a
                    case ProfiledVelocity -> ffController.calculate(setpoint.position,setpoint.velocity, measurements.getPosition());

                    default -> 0;
                };
                
            }

            //if using a built-in controller, sends the output to the motor controller
            if (location == ControllerLocation.MOTOR) {
                setOutput(setpoint.position * measurements.getGearRatio(), controlMode, feedForward);
                return;
            }

            //calculate the output of the pid controller + feedForward 
            output = pidController.calculate(measurement, setpoint.position) + feedForward;

            if (Math.abs(output) <= motorVoltageDeadBand) {
                output = 0;
            }

            //sends the motor output to the motor
            setOutput(Math.clamp(output, maxMinOutput[1], maxMinOutput[0]), ControlMode.Voltage, 0);

        } finally {
            setpointLock.unlock();
        }
    }

    /**
     * wraps the setpoint so the controller takes the shortest way to it
     *
     * @param measurement the current position of the controller
     * @param setpoint    the setpoint to wrap
     * @return the setpoint that is closest to the measurement
     */
    private double calculatePositionWrapping(double measurement, double setpoint) {
        double errorBound = (wrappingMinMax[1] - wrappingMinMax[0]) / 2.0;

        return MathUtil.inputModulus(setpoint - measurement, -errorBound, errorBound) + measurement;
    }

    /**
     * limits a position to be within the soft limits
     * (does nothing if the soft limits are disabled)
     *
     * @param setPoint the position to limit
     * @return the position within the soft limits
     */
    private double checkSoftLimitForPosition(double setPoint){
        if(softLimits == null) return setPoint;
        return Math.clamp(setPoint, softLimits[0], softLimits[1]);
    }

    /**
     * actually sends the output to the motor
     *
     * @param output      the output to send (volts for Voltage, -1 to 1 for DutyCycle,
     *                    and motor rotations or motor rotations per second for the pid control modes)
     * @param controlMode the control mode of the output
     * @param feedForward the feed forward to add to the output in volts (only used in the pid control modes)
     */
    protected abstract void setOutput(double output, ControlMode controlMode, double feedForward);

    /**
     * updates the inputs of the controller
     * this will be used for logging
     */
    public void update() {
        //locks and updates the setPoints of the controller (setPoint, goal and controlMode)
        try {
            setpointLock.lock();

            if (RobotState.isDisabled() && !(this.controlMode == ControlMode.Follower)) {
                controlMode = ControlMode.Stopped;
                stopMotorOutput();
            }

            inputs.controlMode = controlMode.name();
            inputs.setpoint = setpoint.position;
            TrapezoidProfile.State goal = this.goal;

            inputs.goal = goal == null ? 0 : goal.position;
        } finally {
            setpointLock.unlock();
        }

        //updates the measurements of the controller (position, velocity, acceleration)
        inputs.position = measurements.getPosition();
        inputs.velocity = measurements.getVelocity();
        inputs.acceleration = measurements.getAcceleration();

        if (isRunningPIDTuning) Telemetry.log(name + "FeedForward", feedForward);

        updateInputs(motorInputs);

        motorInputs.fillInputs(inputs);

        Logger.processInputs("Motors/" + name, inputs);
    }

    /**
     * updates the inputs of the controller (only for motor specif logging)
     *
     * @param inputs the inputs of the controller
     */
    protected abstract void updateInputs(MotorInputs inputs);

    /**
     * gets the current control mode of the controller
     *
     * @return the current control mode of the controller
     */
    public ControlMode getControlMode() {
        try {
            setpointLock.lock();
            return controlMode;
        } finally {
            setpointLock.unlock();
        }
    }

    /**
     * gets the current position of the motor after gear ratio (default is rotations)
     *
     * @return the current position of the motor after gear ratio
     */
    public double getPosition() {
        return measurements.getPosition();
    }

    /**
     * gets the current velocity of the motor after gear ratio (default is rotations per second)
     *
     * @return the current velocity of the motor after gear ratio
     */
    public double getVelocity() {
        return measurements.getVelocity();
    }

    /**
     * gets the current acceleration of the motor after gear ratio (default is rotations per second squared)
     *
     * @return the current acceleration of the motor after gear ratio
     */
    public double getAcceleration() {
        return measurements.getAcceleration();
    }

    /**
     * gets the current setpoint of the controller (if using profiled control mode, this will be the next setpoint (not the goal always)
     *
     * @return the current setpoint of the controller
     */
    public double getSetpoint() {
        try {
            setpointLock.lock();
            return setpoint.position;
        } finally {
            setpointLock.unlock();
        }
    }

    /**
     * if using profiled control mode, this will return the goal of the controller (the end state)
     * if not using profiled control mode, this will return the setpoint of the controller
     *
     * @return the current goal of the controller
     */
    public TrapezoidProfile.State getGoal() {

        try {
            setpointLock.lock();
            return controlMode.needMotionProfile() ? goal : setpoint;
        } finally {
            setpointLock.unlock();
        }
    }

    /**
     * gets the current PID gains of the controller (will only include P, I, D, maybe F)
     *
     * @return the current PID gains of the controller (the motion magic gains, if those are the only ones)
     */
    public PIDFGains getPIDF() {
        return currentGains != null ? currentGains : motionMagicGains;
    }

    /**
     * compares the measurement with the final target (in profiled modes: the goal, and not the current point of the profile)
     * the gains need a tolerance for this, in the units of the measurements
     *
     * @return true if the motor is at the target. Always false while the motor is stopped or isn't using pid
     */
    public boolean atSetpoint() {
        try {
            setpointLock.lock();

            if (!controlMode.needPID()) return false;

            double target = controlMode.needMotionProfile() ? goal.position : setpoint.position;
            double measurement = controlMode.isPositionControl() ? getPosition() : getVelocity();

            if (wrappingMinMax != null && controlMode.isPositionControl())
                target = calculatePositionWrapping(measurement, target);

            PIDFGains gains = motionMagicEnabled && controlMode.needMotionProfile() ? motionMagicGains : currentGains;

            return Math.abs(target - measurement) <= gains.getTolerance();
        } finally {
            setpointLock.unlock();
        }
    }

    /**
     * sets the motor as a follower to another motor,
     * this will make the motor follow the output of the master motor
     * (this will make the motor ignore any reference set to it)
     * can only be undone by restarting the code
     *
     * @param master the primary motor controller (the one that this motor will follow)
     * @param invert true, if the motor should follow the master in reverse
     *               (if the master spins clockwise, this motor will spin counter-clockwise)
     */
    public void setMotorAsFollower(MarinersController master, boolean invert) {
        if (master.getClass() != this.getClass())
            throw new IllegalArgumentException("cannot set a motor as follower to a different kind of motor");

        try {
            setpointLock.lock();
            controlMode = ControlMode.Follower;
        } finally {
            setpointLock.unlock();
        }

        setMotorFollower(master, invert);
    }

    /**
     * sends the follower settings to the motor
     *
     * @param master the primary motor controller (the one that this motor will follow)
     * @param invert true, if the motor should follow the master in reverse
     */
    protected abstract void setMotorFollower(MarinersController master, boolean invert);

    /**
     * sets the reference of the controller
     *
     * @param setpoint             the setpoint of the controller (needs to be appropriately set for the control mode)
     * @param controlMode          the control mode of the controller
     * @param arbitraryFeedForward the feed forward of the controller that is set by the reference
     */
    public void setReference(double setpoint, ControlMode controlMode, double arbitraryFeedForward) {

        Objects.requireNonNull(controlMode, "Control mode cannot be null");

        // with motion magic, the motor controller has its own gains and profile
        boolean isMotionMagic = motionMagicEnabled && controlMode.needMotionProfile();

        if (controlMode.needPID() && !isMotionMagic)
            Objects.requireNonNull(pidController, "PID control on mode requires pid gains");

        if (controlMode.needMotionProfile() && !isMotionMagic)
            Objects.requireNonNull(profileConstraints, "Profiled control mode requires a profile");

        try {
            setpointLock.lock();

            if (this.controlMode == ControlMode.Follower) return;

            if (RobotState.isDisabled()) {
                if (this.controlMode != ControlMode.Stopped) {
                    stopMotorOutput();
                    this.controlMode = ControlMode.Stopped;
                }
                return;
            }

            if (controlMode == ControlMode.Follower) {
                DriverStationErrors.reportError("cannot set reference to a follower motor", true);
                return;
            }

            if (!isMotionMagic) startProfileFromMeasurement(controlMode);
            if (controlMode != this.controlMode && pidController != null) pidController.reset(); // forget the old integral
            this.controlMode = controlMode;
            this.arbitraryFeedForward = arbitraryFeedForward;

            switch (controlMode) {
                case Voltage -> this.setpoint.position = Math.clamp(setpoint, maxMinOutput[1], maxMinOutput[0]);
                case DutyCycle ->
                        this.setpoint.position = Math.clamp(setpoint, maxMinOutput[1] / 12, maxMinOutput[0] / 12);
                case Position, Velocity -> this.setpoint.position = setpoint;
                case ProfiledPosition, ProfiledVelocity -> this.goal = new TrapezoidProfile.State(setpoint, 0);

                default -> stopMotorOutput();
            }

        } finally {
            setpointLock.unlock();
        }
    }

    /**
     * sets the reference of the controller
     *
     * @param setpoint    the setpoint of the controller (needs to be appropriately set for the control mode)
     * @param controlMode the control mode of the controller
     */
    public void setReference(double setpoint, ControlMode controlMode) {
        setReference(setpoint, controlMode, 0);
    }

    /**
     * sets the reference of the controller
     *
     * @param goal        the goal of the controller (needs to be appropriately set for the control mode)
     *                    when using profiled position control mode, this would be the position and velocity of the controlled value
     *                    when using profiled velocity control mode, this would be the velocity and acceleration of the controlled value
     *                    this will be used when the end state first derivative is not zero
     * @param controlMode the control mode of the controller (needs to be ProfiledPosition or ProfiledVelocity)
     */
    public void setReference(TrapezoidProfile.State goal, ControlMode controlMode) {

        Objects.requireNonNull(goal, "Goal cannot be null");

        Objects.requireNonNull(controlMode, "Control mode cannot be null");

        if (!controlMode.needMotionProfile()) {
            throw new IllegalArgumentException("Goal is only valid for Profiled control modes");
        }

        if (!motionMagicEnabled) Objects.requireNonNull(pidController, "PID control on mode requires pid gains");

        if (!motionMagicEnabled) Objects.requireNonNull(profileConstraints, "Profiled control mode requires a profile");

        try {
            setpointLock.lock();

            if (this.controlMode == ControlMode.Follower) return;

            if (RobotState.isDisabled()) {
                if (this.controlMode != ControlMode.Stopped) {
                    stopMotorOutput();
                    this.controlMode = ControlMode.Stopped;

                }
                return;
            }

            if (controlMode == ControlMode.Follower) {
                DriverStationErrors.reportError("cannot set reference to a follower motor", true);
                return;
            }

            if (!motionMagicEnabled) startProfileFromMeasurement(controlMode);
            if (controlMode != this.controlMode && pidController != null) pidController.reset(); // forget the old integral
            this.controlMode = controlMode;
            this.goal = new TrapezoidProfile.State(goal.position, goal.velocity);
        } finally {
            setpointLock.unlock();
        }
    }
    /** starts the profile from the real measured state when entering a profiled mode */
    private void startProfileFromMeasurement(ControlMode newMode) {
        if (!newMode.needMotionProfile() || newMode == this.controlMode) return;

        if (newMode == ControlMode.ProfiledPosition) {
            setpoint = new TrapezoidProfile.State(getPosition(), getVelocity());
        }
        else {
            setpoint = new TrapezoidProfile.State(getVelocity(), 0);
        }
    }
    /**
     * stops the motor (stops the pid controller and motor output) until a new reference is set
     */
    public void stopMotor() {
        try {
            setpointLock.lock();
            if (controlMode == ControlMode.Follower) return;
            controlMode = ControlMode.Stopped;
        } finally {
            setpointLock.unlock();
        }
        stopMotorOutput();
    }

    /**
     * sets the motor idle mode
     *
     * @param brake true if the motor should brake when idle, false if the motor should coast when idle
     */
    public abstract void setMotorIdleMode(boolean brake);

    /**
     * actually sets the motor output to 0
     */
    protected abstract void stopMotorOutput();

    /**
     * sets the voltage output of the controller
     * equivalent to {@link #setReference(double, ControlMode)} with ControlMode.Voltage
     *
     * @param voltage the voltage output of the controller
     */
    public void setVoltage(double voltage) {
        setReference(voltage, ControlMode.Voltage);
    }

    /**
     * sets the voltage output of the controller
     * equivalent to {@link #setReference(double, ControlMode)} with ControlMode.Voltage
     *
     * @param voltage the voltage output of the controller
     */
    public void setVoltage(org.wpilib.units.measure.Voltage voltage) {
        setVoltage(voltage.baseUnitMagnitude());
    }

    /**
     * sets the duty cycle output of the controller
     * equivalent to {@link #setReference(double, ControlMode)} with ControlMode.DutyCycle
     *
     * @param dutyCycle the duty cycle output of the controller (from -1 to 1)
     */
    public void setDutyCycle(double dutyCycle) {
        setReference(dutyCycle, ControlMode.DutyCycle);
    }

    /**
     * sets the pid gains of the controller
     *
     * @param gains the pid gains of the controller
     * @throws IllegalArgumentException if the gains are null
     */
    public void setPIDF(PIDFGains gains) {
        Objects.requireNonNull(gains, "Gains cannot be null");

        this.currentGains = gains;

        pidController = gains.createPIDController(1 / RUN_HZ);
        setPIDFMotor(gains);
        if (gains.getFGains() != null) setFF(gains.getFGains());
    }

    /**
     * sends the pid gains to the motor
     *
     * @param gains the pid gains of the controller
     */
    protected abstract void setPIDFMotor(PIDFGains gains);


    /**
    * sets the ff gains of the controller
    *
    * @param gains the ff gains of the controller
    * @throws IllegalArgumentException if the gains are null
    */
    private void setFF(FFGains gains) {
        Objects.requireNonNull(gains, "Gains cannot be null");

        ffController = gains.createFFController();
        setFFMotor(gains);
    }

    /** pushes the ff gains to the motor (only motors that support it override this) */
    protected void setFFMotor(FFGains gains) {};

    /**
     * sets the motion magic gains of the controller and enables motion magic
     * after calling this, the profiled control modes will run the motion profile on the motor controller,
     * so there is no need to set a profile
     * WARNING only use this with motors that support motion magic (TalonFX),
     * on other motors the profiled control modes will not send any output
     *
     * @param gains the pid gains, feed forward, max acceleration, and max jerk of the controller
     *              (the units are motor rotations, before gear ratio)
     *              (ProfiledPosition doesn't move without a max velocity, ProfiledVelocity doesn't use it)
     * @throws NullPointerException if the gains are null
     */
    public void setMotionMagic(PIDFGains gains) {
        Objects.requireNonNull(gains, "Gains cannot be null");

        motionMagicGains = gains;
        motionMagicTuner = gains.createPIDController(1 / RUN_HZ);

        setMotionMagicMotor(gains);
        motionMagicEnabled = true;
    }

    /**
     * sends the motion magic gains to the motor (only motors that support it override this)
     *
     * @param gains the pid gains, feed forward, max acceleration, and max jerk of the controller
     */
    protected void setMotionMagicMotor(PIDFGains gains) {};

    /**
     * sends a motion magic target to the motor
     * (called by the controller, to set a target use {@link #setReference(double, ControlMode)})
     *
     * @param controlMode the control mode of the target (needs to be ProfiledPosition or ProfiledVelocity)
     * @param setpoint    the target in motor rotations or motor rotations per second (before gear ratio)
     */
    private void setMotionMagicOutput(ControlMode controlMode, double setpoint) {
        setControl(controlMode, setpoint);
    }

    /**
     * actually sends the motion magic target to the motor (only motors that support it override this)
     *
     * @param controlMode the control mode of the target (needs to be ProfiledPosition or ProfiledVelocity)
     * @param setpoint    the target in motor rotations or motor rotations per second (before gear ratio)
     */
    protected void setControl(ControlMode controlMode, double setpoint) {};

    /**
    * sets the current limit and current threshold for the motor
    * the numbers mean different things on each motor controller:
    * <ul>
    * <li>TalonFX: currentLimit is the stator limit, currentThreshold is the supply limit (can be lower than the stator limit)
    * <li>Spark: currentLimit is the smart limit, and above currentThreshold the motor shuts off for a moment
    * (has to be higher than currentLimit)
    * </ul>
    *
    * @param currentLimit the current in amps that the motor will try to stay below
    * @param currentThreshold the second limit in amps, see above
    */
    public abstract void setCurrentLimits(int currentLimit, int currentThreshold);

    /**
     * Enables position wrapping for the controller.
     * This method is used to wrap the position to be within a specified range.
     * For example, if the minimum is 0 and the maximum is 1,
     * and the position is 1.5, the position will be wrapped to 0.5.
     * This is useful for systems that have a continuous range of motion.
     * (like a swerve steer)
     * DO NOT USE THIS FOR SYSTEMS THAT HAVE A LIMITED RANGE OF MOTION
     * (like an elevator) OR CAN BE DAMAGED BY WRAPPING
     * (like a turret)
     *
     * @param minMax An array containing the minimum and maximum values for position wrapping.
     *               The array should have exactly two elements: the minimum value first, then the maximum value.
     *               If null, position wrapping will be disabled.
     * @throws IllegalArgumentException if the array length is not 2 or null.
     */
    public void enablePositionWrapping(Double[] minMax) {
        if (minMax != null && minMax.length != 2) {
            throw new IllegalArgumentException("minMax must have exactly 2 elements");
        }

        wrappingMinMax = minMax;
    }

    /** how often the same problem can be sent to the driver station (in seconds) */
    private static final double REPORT_PERIOD_SECONDS = 1;

    /** a problem of the motor, the alert stays on the dashboard until the problem is gone */
    private static final class Report {
        private final Alert alert;
        private double lastReportTime = Double.NEGATIVE_INFINITY;

        private Report(String text, Alert.Level level) {
            alert = new Alert(text, level);
        }
    }

    private final Map<String, Report> reports = new ConcurrentHashMap<>();

    /**
     * turns on the alert of the message, and sends it to the driver station (not more than once every
     * {@link #REPORT_PERIOD_SECONDS}, because a disconnected motor fails every time the controller runs)
     */
    private void report(String message, String text, Alert.Level level) {
        Report report = reports.computeIfAbsent(message, key -> new Report(text, level));

        synchronized (report) {
            report.alert.setText(text);
            report.alert.set(true);

            double now = Timer.getMonotonicTimestamp();
            if (now - report.lastReportTime < REPORT_PERIOD_SECONDS) return;
            report.lastReportTime = now;
        }

        if (level == Alert.Level.HIGH) DriverStationErrors.reportError(text, false);
        else DriverStationErrors.reportWarning(text, false);
    }

    /**
     * reports an error to the driver station and the dashboard
     *
     * @param message the message to report (for example, "error setting current limits")
     * @param error   the error code (for example, "current limit too low")
     */
    protected void reportError(String message, String error) {
        report(message, message + " for " + name + " motor with errorCode: " + error, Alert.Level.HIGH);
    }

    /**
     * reports a warning to the driver station and the dashboard
     *
     * @param message the message to report (for example, "warning setting current limits")
     */
    protected void reportWarning(@SuppressWarnings("SameParameterValue") String message) {
        report(message, message + " for " + name, Alert.Level.MEDIUM);
    }

    /**
     * turns off the alert of an error that was reported before (does nothing if there wasn't one)
     *
     * @param message the same message that was given to {@link #reportError(String, String)}
     */
    protected void clearError(String message) {
        Report report = reports.get(message);
        if (report == null) return;

        synchronized (report) {
            report.alert.set(false);
        }
    }

    /**
     * Enables position wrapping for the controller.
     * This method is used to wrap the position to be within a specified range.
     * For example, if the minimum is 0 and the maximum is 1,
     * and the position is 1.5, the position will be wrapped to 0.5.
     * This is useful for systems that have a continuous range of motion.
     * (like a swerve steer)
     * DO NOT USE THIS FOR SYSTEMS THAT HAVE A LIMITED RANGE OF MOTION
     * (like an elevator) OR CAN BE DAMAGED BY WRAPPING
     * (like a turret)
     *
     * @param minimum the minimum value
     * @param maximum the maximum value
     */
    public void enablePositionWrapping(double minimum, double maximum) {
        enablePositionWrapping(new Double[]{minimum, maximum});
    }

    /**
     * Disables position wrapping for the controller.
     */
    public void disablePositionWrapping() {
        enablePositionWrapping(null);
    }

    /**
     * Checks if position wrapping is enabled for the controller.
     *
     * @return true if position wrapping is enabled, false otherwise.
     */
    public boolean isPositionWrappingEnabled() {
        return wrappingMinMax != null;
    }

    /**
     * Enables soft limits for the controller.
     * In the position control modes, the target will be limited to be within the soft limits.
     * In the other control modes, the setpoint will be 0 if the position is past a limit and the setpoint pushes further past it.
     * WARNING this does not limit ProfiledVelocity when motion magic is enabled
     *
     * @param limits An array containing the minimum and maximum positions.
     *               The array should have exactly two elements: the minimum value first, then the maximum value.
     *               If null, the soft limits will be disabled.
     * @throws IllegalArgumentException if the array length is not 2 or the minimum is bigger than the maximum.
     */
    public void enableSoftLimits(Double[] limits) {
        if (limits != null && limits.length != 2) {
            throw new IllegalArgumentException("limits must have exactly 2 elements");
        }

        if (limits != null && limits[0] > limits[1]) {
            throw new IllegalArgumentException("min limit must be less than max limit");
        }

        softLimits = limits;
    }

    /**
     * Enables soft limits for the controller.
     *
     * @param min the minimum position
     * @param max the maximum position
     * @throws IllegalArgumentException if the minimum is bigger than the maximum.
     * @see #enableSoftLimits(Double[])
     */
    public void enableSoftLimits(double min, double max) {
        enableSoftLimits(new Double[]{min, max});
    }

    /**
     * Disables the soft limits for the controller.
     */
    public void disableSoftLimits() {
        enableSoftLimits(null);
    }

    /**
     * Checks if the soft limits are enabled for the controller.
     *
     * @return true if the soft limits are enabled, false otherwise.
     */
    public boolean isSoftLimitsEnabled() {
        return softLimits != null;
    }

    /** @return the feed forward that was calculated in the last loop, in volts */
    public double getFeedForward() {
        return feedForward;
    }

    /**
     * sends the pid to the dashboard (the pid values are in Tunables, the feed forward is in Telemetry)
     * that way you can change the pid values on the fly
     * WARNING this will break the feed forward if it is not static (base on the measurement)
     * if using a controller that is on the rio, you can't stop the values from being updated on the board
     * and also feedforward will be updated
     * (both of them until you restart the code)
     */
    public void startPIDTuning() {
        isRunningPIDTuning = true;

        if (pidController != null) Tunables.publish(name + "PID", pidController);
        if (motionMagicTuner != null) Tunables.publish(name + "MotionMagicPID", motionMagicTuner);
    }

    /**
     * stops the pid tuning
     * only does something if started the tuning and using the motor controller on the motor
     */
    public void stopPIDTuning() {
        isRunningPIDTuning = false;
    }

    /**
     * checks if the pid tuning is running
     *
     * @return true if the pid tuning is running
     */
    public boolean isRunningPIDTuning() {
        return isRunningPIDTuning;
    }


    /**
     * sets the measurements of the controller
     *
     * @param measurements the measurements of the controller
     *                     these are the position, velocity, and acceleration of the controlled value
     */
    public void setMeasurements(MarinersMeasurements measurements) {

        Objects.requireNonNull(measurements, "Measurements cannot be null");

        this.measurements = measurements;
    }

    /**
     * gets the measurements of the controller
     *
     * @return the measurements of the controller (position, velocity, and acceleration)
     */
    public MarinersMeasurements getMeasurements() {
        return measurements;
    }

    /**
     * sets the max and min output of the controller in volts
     *
     * @param maxMinOutput the max and min output of the controller in volts
     */
    public void setMaxMinOutput(double[] maxMinOutput) {

        Objects.requireNonNull(maxMinOutput, "Max min output cannot be null");

        setMaxMinOutput(maxMinOutput[0], maxMinOutput[1]);
    }

    /**
     * sets the max and min output of the controller in volts
     *
     * @param max the max output of the controller in volts
     * @param min the min output of the controller in volts
     */
    public void setMaxMinOutput(double max, double min) {
        this.maxMinOutput = new double[]{max, -Math.abs(min)};
        setMaxMinOutputMotor(max, min);
    }

    /**
     * sends the max and min output to the motor
     *
     * @param max the max output of the controller in volts
     * @param min the min output of the controller in volts
     */
    protected abstract void setMaxMinOutputMotor(double max, double min);

    /**
     * sets the profile of the controller
     *
     * @param constraints the constraints of the profile (needs to be appropriately set for the control mode)
     *                    normally, this would be the max velocity and acceleration of the controlled value,
     *                    but if used profiled velocity control, this would be the max acceleration and jerk
     */
    public void setProfile(TrapezoidProfile.Constraints constraints) {

        Objects.requireNonNull(constraints, "Constraints cannot be null");

        profileConstraints = constraints;
    }

    /**
     * sets the profile of the controller
     *
     * @param first_derivative  the max value of the first derivative of the controlled value (for example, if using position control, this would be velocity)
     * @param second_derivative the max value of the second derivative of the controlled value (for example, if using position control, this would be acceleration)
     */
    public void setProfile(double first_derivative, double second_derivative) {
        profileConstraints = new TrapezoidProfile.Constraints(first_derivative, second_derivative);
    }

    /**
     * sets the deadband of the motor in duty cycle
     * if the motor output is less than this value, the motor will not put out any power
     *
     * @param deadBand the deadband of the motor in duty cycle
     */
    public void setMotorDeadBandDutyCycle(double deadBand) {
        motorVoltageDeadBand = Math.abs(deadBand) * 12;
        setMotorDeadBandDutyCycleMotor(deadBand);
    }

    /**
     * sends the deadband to the motor
     *
     * @param deadBand the deadband of the motor in duty cycle
     */
    protected abstract void setMotorDeadBandDutyCycleMotor(double deadBand);

    /**
     * is the motor inverted
     * true if counterclockwise is positive, false if clockwise is positive
     * a TalonFX already starts with counterclockwise as positive, so there only false changes the direction
     *
     * @param inverted true if the motor is inverted, false if the motor is not inverted
     */
    public abstract void setMotorInverted(boolean inverted);

    /**
     * resets the motor encoder
     * (only works if the measurements are based on the encoder)
     */
    public void resetMotorEncoder() {
        setMotorEncoderPosition(0);
    }

    /**
     * sets the motor encoder position
     * (only works if the measurements are based on the encoder)
     * the value is multiplied by the gear ratio
     *
     * @param position the position of the motor encoder (default is rotations)
     */
    public void setMotorEncoderPosition(double position) {
        setMotorEncoderPositionMotor(position);
        // the motor is measured again only in the next loop, and a profile that starts before that needs the new position
        measurements.setCurrentPosition(position);
    }

    protected abstract void setMotorEncoderPositionMotor(double position);


    /**
     * creates the controller without any pid control or feed forward
     *
     * @param name     the name of the motor
     * @param location the location of the controller where it is running
     */
    protected MarinersController(String name, ControllerLocation location) {

        Objects.requireNonNull(name, "Name cannot be null");

        if (name.isBlank()) {
            throw new IllegalArgumentException("Name cannot be blank");
        }

        Objects.requireNonNull(location, "Location cannot be null");

        this.name = name;
        this.location = location;

        this.RUN_HZ = ControllerMaster.getInstance().addController(this, location);
    }
}
