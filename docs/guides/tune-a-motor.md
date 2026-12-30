# Tune a motor

A person runs the motor. An agent can read the logs, calculate gains and change the constants.

## Units
Everything is after the gear ratio, so it describes the mechanism and not the motor.

| Gain | Unit (drive motors use meters instead of rotations) |
|---|---|
| kP, position | volts per rotation of error |
| kP, velocity | volts per rotation per second of error |
| kS, kG | volts |
| kV | volts per rotation per second |
| kA | volts per rotation per second² |

`MarinersSimMotor` is the exception: its kV and kA are per **radian**, so divide by 2π.

⚠️ TalonFX with `ControllerLocation.MOTOR`: the library currently divides kP, kI and kD by 12 as well. See
[open decisions](../open-decisions.md) before tuning one.

## Steps
1. **Feedforward first.** Run SysId in both directions, quasistatic and dynamic, and open the log in the SysId
   tool. `ExampleFlywheel` shows how to add SysId to a subsystem. Put kS, kV and kA in `FFGains`. Arms and
   elevators also need kG and a `GravityType`.
2. **Check it without PID.** With kP = 0, the velocity should already be close to the target.
3. **Raise kP** until it reaches the target quickly, and lower it if it shakes. Add kD only if it overshoots.
   Use kI last, and with an iZone.
4. **Set a tolerance** in `PIDFGains`. `atSetpoint()` needs it, and without one it is almost never true.
5. **Profiles:** for `ProfiledPosition`, `setProfile` takes max velocity and max acceleration. For
   `ProfiledVelocity` it takes max acceleration and max jerk.

`startPIDTuning()` publishes P, I and D, so you can change them while the robot runs. They are lost on restart, so
copy the good values into the constants.

## What to look at
In AdvantageScope, `Motors/<motor name>` has the measured position and velocity, the setpoint, the goal, the
voltage and the current. Compare the setpoint with the measurement.

| You see | Usually means |
|---|---|
| Always a little below the target | kS or kV too small, or kG missing |
| Fast shaking around the target | kP too high |
| Slow swinging around the target | kI too high, or kD missing |
| Runs away from the target | Wrong inversion. Disable immediately |
| Right in simulation, wrong on the robot | Unit or gear ratio mistake |
