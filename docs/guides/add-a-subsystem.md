# Add a subsystem

Copy `src/main/java/frc/robot/subsystems/ExampleFlywheel` and its test in `src/test/java`. Every mechanism has
the same parts:

| File | Job |
|---|---|
| `XConstants` | CAN IDs, gains, limits. Write the unit next to every number |
| `XIO` | Interface: the inputs we measure (`@AutoLog`) and what we can tell the hardware to do |
| `XIOReal` | Real motors, using `MarinersTalonFX` or a Spark class from `frc/util/MarinersController` |
| `XIOSim` | `MarinersSimMotor`, so it works without a robot |
| `X` | The subsystem: logs the inputs, decides, and creates its commands |
| `XTest` | Runs the subsystem in simulation |

**Why the IO layer?** The subsystem only knows the interface. The same code then runs on the robot, in simulation
and in log replay, where the inputs come from a match we already played.

## Steps
1. Copy the folder and rename everything. The class `XInputsAutoLogged` is generated when you compile.
2. Set the constants. Check that no other device on the same CAN bus uses the ID. The drive IDs are in
   `DevBotConstants`, and the gyro is in `DriveBaseConstants`.
3. In `XIO`, keep only the inputs and actions this mechanism needs. Give the methods empty defaults, because
   replay uses `new XIO() {}`.
4. Read sensors only in `updateInputs`. Everything else in the subsystem uses `inputs`. A sensor that is read
   directly is missing from the log, so replay gives a different result.
5. Write the test before you connect it to a button. Extend `frc.SimTest`, schedule a command, call
   `step(seconds)` and check the result.
6. Create the subsystem in `RobotContainer` and add its buttons in `configureBindings()`.
7. Run `.\gradlew build`.

## Commands
Create commands with methods in the subsystem, such as `flywheel.spinAt(50)`. Subsystems should not change
each other. Combine them in `RobotContainer`, or in `frc/robot/commands` when the logic is long:

```java
// spin up, and shoot only when the speed is right
flywheel.spinAt(50).alongWith(Commands.waitUntil(flywheel::isReady).andThen(feeder.feed()));
```

Every command that spins or drives something needs an end that stops it. `runEnd(...)` does that. A mechanism that
has to stay up is different, see below.

## Arms, elevators and everything that holds a position
A stopped arm falls, so it always needs a target:
- Make a `stow()` command with `run(...)` that sets the resting position, and use it as the default command.
- Disabling the robot clears the target of every motor. The default command sets it again after enabling.
- Commands that move the arm end by setting the resting position, not with `stopMotor()`. Default commands don't run
  in the middle of a sequence.

Set these in the constructor of the IO class:
- `setProfile(maxVelocity, maxAcceleration)` and `enableSoftLimits(min, max)`
- `setMotorIdleMode(true)`: brake, so it doesn't drop when disabled
- `setMotorEncoderPosition(start)`: without an absolute encoder, the arm has to be there every time the code starts
- `kG` in `FFGains`, with `GravityType.PIVOT` or `GravityType.ELEVATOR`. For `PIVOT`, 0 rotations must be horizontal

`MarinersSimMotor` has **no gravity**, so kG pushes a simulated arm away from its target. Add gravity to the
simulation and pass it to the motor with `new MarinersSimMotor(name, new ArmSim())`:

```java
class ArmSim extends DCMotorSim {
    ArmSim() { // the simulation needs kV and kA in radians
        super(LinearSystemId.createDCMotorSystem(KV / (2 * Math.PI), KA / (2 * Math.PI)),
                DCMotor.getKrakenX60(1).withReduction(GEAR_RATIO));
    }

    @Override
    protected Matrix<N2, N1> updateX(Matrix<N2, N1> state, Matrix<N1, N1> voltage, double dt) {
        double gravityVolts = KG * Math.cos(state.get(0, 0)); // an elevator: just KG
        return super.updateX(state, voltage.minus(VecBuilder.fill(gravityVolts)), dt);
    }
}
```

## Common mistakes
- Velocity is in rotations per **second**. Divide RPM by 60.
- `ProfiledPosition` and `ProfiledVelocity` crash if `setProfile` was not called.
- `MarinersSimMotor` takes kV and kA in **radians**, and `FFGains` takes them in **rotations**.
- `setCurrentLimits(limit, threshold)` is different on each motor controller. On a Spark, the threshold has to be
  higher than the limit.
- `setMotorInverted(true)` changes nothing on a TalonFX. Use `false` to flip it.
