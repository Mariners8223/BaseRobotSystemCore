package frc.util;

import frc.util.MarinersController.MarinersController;

public class FFGains {
    private final double _kS, _kV, _kA, _kG;
    private final MarinersController.GravityType _GravityType;
    public FFGains(double kS, double kV) {
        this._kS = kS;
        this._kV = kV;
        this._kA = 0;
        this._kG = 0;
        this._GravityType = MarinersController.GravityType.NONE;
    }
    public FFGains(double kS, double kV, double kA) {
        this._kS = kS;
        this._kV = kV;
        this._kA = kA;
        this._kG = 0;
        this._GravityType = MarinersController.GravityType.NONE;
    }
    public FFGains(double kS, double kV, double kA, double kG, MarinersController.GravityType GravityType) {
        this._kS = kS;
        this._kV = kV; 
        this._kA = kA;
        this._kG = kG;
        if (GravityType == null) {
            throw new IllegalArgumentException("GravityType must be GravityType.NONE/GravityType.ELEVATOR/GravityType.PIVOT!");
        }
        this._GravityType = GravityType;
    }
    public double getS() {
        return this._kS;
    }
    public double getV(){
        return this._kV;
    }
    public double getA(){
        return this._kA;
    }
    public double getG(){
        return this._kG;
    }
    public MarinersController.GravityType getGtype(){
        return this._GravityType;
    }

    public static FFController fromController(FFController controller) {
      return new FFController(controller.getKS(), controller.getKV(), controller.getKA(), controller.getKG(), controller.getGravityType());
    }

    public FFController createFFController() {
      var controller = new FFController(_kS, _kV, _kA, _kG ,_GravityType);
      return controller;
    }

    @Override
    public boolean equals(Object gains) {
      assert gains instanceof FFGains;

      FFGains ffGains = (FFGains)gains;

      return ffGains._kS == this._kS &&
        ffGains._kV == this._kV &&
        ffGains._kA == this._kA &&
        ffGains._kG == this._kG &&
        ffGains._GravityType == this._GravityType;
    }
}
    