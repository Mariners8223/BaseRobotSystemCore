package frc.robot.subsystems.ExampleFlywheel;

import frc.util.FFGains;
import frc.util.MarinersController.MarinersController;
import frc.util.PIDFGains;
import edu.wpi.first.math.trajectory.TrapezoidProfile;

final class FlywheelConstants {
    static final int LEAD_MOTOR_ID = 19;
    static final int FOLLOWER_MOTOR_ID = 20;

    static final MarinersController.ControllerLocation CONTROLLER_LOCATION = MarinersController.ControllerLocation.RIO;

    // from SysId, in volts and rotations
    static final double KS = 0.0057965;
    static final double KV = 0.11371;
    static final double KA = 0.0048359;

    static final PIDFGains GAINS = new PIDFGains(0.05, 0, 0, new FFGains(KS, KV, KA));

    // max acceleration (rotations per second^2) and max jerk (rotations per second^3)
    static final TrapezoidProfile.Constraints PROFILE = new TrapezoidProfile.Constraints(100, 1000);

    static final int CURRENT_LIMIT = 40;
    static final int CURRENT_THRESHOLD = 30;

    /** how close to the target counts as ready, in rotations per second */
    static final double VELOCITY_TOLERANCE = 1;

    private FlywheelConstants() {}
}
