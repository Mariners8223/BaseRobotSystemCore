package frc.robot.subsystems.TestForPidAndFF;

import frc.util.FFGains;
import frc.util.PIDFGains;
import frc.util.MarinersController.MarinersController;
import frc.util.MarinersController.MarinersController.GravityType;

public class testConstants {
    public static final MarinersController.GravityType GRAVITY_TYPE = MarinersController.GravityType.NONE;
    public static final double kp = 0.2;
    public static final double ki = 0;
    public static final double kd = 0;
    
    public static final double ks = 0.312;
    public static final double kv = 0.1196;
    public static final double ka = 0.0273;
    public static final double kg = 0;

    public static final double MOTION_MAGIC_VELOCITY = 5;
    public static final double MOTION_MAGIC_ACCELERATION = 50;
    public static final double MOTION_MAGIC_JERK = 500;

    public static final double[] limits = {MOTION_MAGIC_VELOCITY, MOTION_MAGIC_ACCELERATION, MOTION_MAGIC_JERK};

    public static final FFGains FF_GAINS = new FFGains(ks, kv, ka, kg, GravityType.NONE);
    public static final PIDFGains PIDF_GAINS = new PIDFGains(kp, ki, kd, FF_GAINS, limits);

    public static final MarinersController.ControllerLocation CONTROLLER_LOCATION = MarinersController.ControllerLocation.RIO;
    public static final int LEAD_MOTOR_ID = 19;
    public static final int FOLLOWER_MOTOR_ID = 20;

}
