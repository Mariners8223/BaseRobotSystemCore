package frc.util;

import org.wpilib.math.controller.PIDController;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.trajectory.TrapezoidProfile;
import java.util.Objects;

public class PIDFGains {
    private final double _kP, _kI, _kD, _tolerance, _iZone, _Period, _maxVelocity, _maxAcceleration;
    private final FFGains _ffGains;

    public PIDFGains(double kP, double kI, double kD, FFGains ffGains, double tolerance, double iZone) {
      this._kP = kP;
      this._kI = kI;
      this._kD = kD;
      this._ffGains = ffGains;
      this._tolerance = tolerance;
      this._iZone = iZone;
      this._maxAcceleration = 0;
      this._maxVelocity = 0;
      this._Period = 0.02;
    }

    public PIDFGains(double kP, double kI, double kD, FFGains ffGains, double tolerance, double iZone, double period) {
      this._kP = kP;
      this._kI = kI;
      this._kD = kD;
      this._ffGains = ffGains;
      this._tolerance = tolerance;
      this._iZone = iZone;
      this._maxAcceleration = 0;
      this._maxVelocity = 0;
      this._Period = period;
    }

    public PIDFGains(double kP, double kI, double kD) {
      this._kP = kP;
      this._kI = kI;
      this._kD = kD;
      this._ffGains = new FFGains(0,0);
      this._tolerance = 0;
      this._iZone = Double.POSITIVE_INFINITY; // no limit. 0 would turn the integral off
      this._maxAcceleration = 0;
      this._maxVelocity = 0;
      this._Period = 0.02;
    }

    public PIDFGains(double kP, double kI, double kD, FFGains ffGains) {
      this._kP = kP;
      this._kI = kI;
      this._kD = kD;
      this._ffGains = ffGains;
      this._tolerance = 0;
      this._iZone = Double.POSITIVE_INFINITY; // no limit. 0 would turn the integral off
      this._maxAcceleration = 0;
      this._maxVelocity = 0;
      this._Period = 0.02;
    }

    public PIDFGains(double kP, double kI, double kD, double maxVelocity, double maxAcceleration) {
      this._kP = kP;
      this._kI = kI;
      this._kD = kD;
      this._ffGains = new FFGains(0,0);
      this._tolerance = 0;
      this._iZone = Double.POSITIVE_INFINITY; // no limit. 0 would turn the integral off
      this._maxVelocity = maxVelocity;
      this._maxAcceleration = maxAcceleration;
      this._Period = 0.02;
    }

    public PIDFGains(double kP, double kI, double kD, FFGains ffGains, double tolerance, double iZone, double maxVelocity, double maxAcceleration) {
      this._kP = kP;
      this._kI = kI;
      this._kD = kD;
      this._ffGains = ffGains;
      this._tolerance = tolerance;
      this._iZone = iZone;
      this._maxVelocity = maxVelocity;
      this._maxAcceleration = maxAcceleration;
      this._Period = 0.02;
    }

    public PIDFGains(double kP, double kI, double kD, FFGains ffGains, double tolerance, double iZone, double period, double maxVelocity, double maxAcceleration) {
      this._kP = kP;
      this._kI = kI;
      this._kD = kD;
      this._ffGains = ffGains;
      this._tolerance = tolerance;
      this._iZone = iZone;
      this._maxVelocity = maxVelocity;
      this._maxAcceleration = maxAcceleration;
      this._Period = period;
    }

    public double getMaxVelocity() {
      return _maxVelocity;
    }

    public double getMaxAcceleration() {
      return _maxAcceleration;
    }

    public double getIZone() {
        return _iZone;
    }

    public double getP() {
      return this._kP;
    }

    public double getI() {
      return this._kI;
    }

    public double getD() {
      return this._kD;
    }

    public FFGains getFGains() {
      return this._ffGains;
    }

    public double getTolerance() {
      return this._tolerance;
    }

    /** @return the same gains, with the P, I and D of the controller (they change while tuning) */
    public PIDFGains withPID(PIDController controller) {
      return new PIDFGains(controller.getP(), controller.getI(), controller.getD(),
        _ffGains, _tolerance, _iZone, _Period, _maxVelocity, _maxAcceleration);
    }

    public PIDController createPIDController() {
      return createPIDController(_Period);
    }

    /**
     * creates the pid controller for a loop that doesn't run at the period of the gains
     *
     * @param period the time between calls to calculate, in seconds
     */
    public PIDController createPIDController(double period) {
      var controller = new PIDController(_kP, _kI, _kD, period);
      controller.setTolerance(_tolerance);
      controller.setIZone(_iZone);
      return controller;
    }

    /** only works if the gains were created with a max velocity and a max acceleration (both have to be positive) */
    public ProfiledPIDController createProfiledPIDController() {
      var controller = new ProfiledPIDController(_kP, _kI, _kD, new TrapezoidProfile.Constraints(_maxVelocity , _maxAcceleration), _Period);
      controller.setTolerance(_tolerance);
      controller.setIZone(_iZone);
      return controller;
    }

    @Override
    public boolean equals(Object gains){
      assert gains instanceof PIDFGains;

      PIDFGains pidGains = (PIDFGains)gains;

      return Objects.equals(pidGains._ffGains, this._ffGains) &&
        pidGains._kP == this._kP &&
        pidGains._kI == this._kI &&
        pidGains._kD == this._kD &&
        pidGains._tolerance == this._tolerance;
    }
  }
