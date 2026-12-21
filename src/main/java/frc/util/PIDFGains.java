package frc.util;

import com.pathplanner.lib.config.PIDConstants;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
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
      this._tolerance = Double.POSITIVE_INFINITY;
      this._iZone = 0;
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
      this._iZone = 0;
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
      this._iZone = 0;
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

    public static PIDFGains fromController(PIDController controller) {
      return new PIDFGains(controller.getP(), controller.getI(), controller.getD());
    }

    public PIDConstants createPIDConstants(){
      return new PIDConstants(_kP, _kI, _kD, Double.POSITIVE_INFINITY);
    }

    public PIDController createPIDController() {
      var controller = new PIDController(_kP, _kI, _kD, _Period);
      controller.setTolerance(_tolerance);
      controller.setIZone(_iZone);
      return controller;
    }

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
        pidGains._kD == pidGains._kD &&
        pidGains._tolerance == this._tolerance;
    }
  }
