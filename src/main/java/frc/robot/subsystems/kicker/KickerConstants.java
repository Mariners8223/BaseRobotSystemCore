package frc.robot.subsystems.kicker;

import frc.util.MarinersController.MarinersController.ControllerLocation;
import frc.util.MarinersController.MarinersSparkBase.MotorType;
import frc.util.PIDFGains;

/** Kicker hardware (two Spark Flex motors, the front one follows the back one) and output. */
public final class KickerConstants {
    public static final ControllerLocation CONTROLLER_LOCATION = ControllerLocation.RIO;
    public static final MotorType MOTOR_TYPE = MotorType.SPARK_FLEX;
    public static final int LEAD_MOTOR_ID = 21;
    public static final int FOLLOWER_MOTOR_ID = 22;
    public static final boolean IS_LEAD_INVERTED = true;
    public static final boolean IS_FOLLOWER_INVERTED_FROM_LEAD = true;

    // Spark Flex: CURRENT_LIMIT is the normal (smart) limit, CURRENT_THRESHOLD the emergency cutoff. The cutoff must
    // be higher.
    public static final int CURRENT_LIMIT = 60;
    public static final int CURRENT_THRESHOLD = 80;

    /** Kicker output while feeding (KickerOn). */
    public static final double DUTY_CYCLE = 1;

    /** Velocity PID. Not sent to the motor yet, so {@link KickerIO#setRPS} crashes until setPIDF is called. */
    public static final double KP = 0;
    private KickerConstants() {}
}
