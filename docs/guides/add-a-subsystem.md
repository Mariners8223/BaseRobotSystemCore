# Add a subsystem

The base has no mechanisms, only the drive base and vision. Every mechanism you add has the same parts
(there is a [template](#template) below):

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
1. Make a folder in `frc/robot/subsystems`, and one for the test in `src/test/java`. Copy the template into them and
   rename everything. The class `XInputsAutoLogged` is generated when you compile.
2. Set the constants. Check that no other device on the same CAN port uses the ID. The drive IDs are in
   `DevBotConstants`, and the gyro is in `DriveBaseConstants`.
3. In `XIO`, keep only the inputs and actions this mechanism needs. Give the methods empty defaults, because
   replay uses `new XIO() {}`.
4. Read sensors only in `updateInputs`. Everything else in the subsystem uses `inputs`. A sensor that is read
   directly is missing from the log, so replay gives a different result.
5. Write the test before you connect it to a button. Extend `frc.SimTest`, schedule a command, call
   `step(seconds)` and check the result.
6. Create the subsystem in `RobotContainer` and add its buttons in `configureBindings()`.
7. Add `XIOReal` to `RealHardwareTest`, and a break for every new test to `CodeBreaks`.
8. Run `.\gradlew build` and `.\gradlew testTheTests`.

## Template
A roller with one motor, to copy from. The code was compiled and tested, without the imports: let VS Code add them
(`ControllerLocation` and `ControlMode` are inside `MarinersController`, and `MOTOR_ID`, `GAINS` and the others
are static imports from `RollerConstants`).

### `RollerConstants`
```java
final class RollerConstants {
    static final int MOTOR_ID = 40;

    // from SysId, in volts and rotations
    static final double KS = 0.006;
    static final double KV = 0.114;
    static final double KA = 0.005;
    static final PIDFGains GAINS = new PIDFGains(0.05, 0, 0, new FFGains(KS, KV, KA));

    // max acceleration (rotations per second^2) and max jerk (rotations per second^3)
    static final TrapezoidProfile.Constraints PROFILE = new TrapezoidProfile.Constraints(100, 1000);

    static final int STATOR_CURRENT_LIMIT = 40; // amps
    static final int SUPPLY_CURRENT_LIMIT = 30; // amps

    private RollerConstants() {}
}
```

### `RollerIO`
```java
public interface RollerIO {
    @AutoLog
    class RollerInputs {
        public double velocity = 0; // rotations per second
    }

    default void updateInputs(RollerInputs inputs) {}

    /** @param velocity in rotations per second */
    default void setVelocity(double velocity) {}

    default void setVoltage(double volts) {}

    default void stop() {}
}
```

### `RollerIOReal`
```java
class RollerIOReal implements RollerIO {
    private final MarinersTalonFX motor =
            new MarinersTalonFX("Roller/Motor", ControllerLocation.RIO, MOTOR_ID, GAINS);

    RollerIOReal() {
        motor.setProfile(PROFILE);
        motor.setCurrentLimits(STATOR_CURRENT_LIMIT, SUPPLY_CURRENT_LIMIT);
    }

    @Override
    public void updateInputs(RollerInputs inputs) {
        inputs.velocity = motor.getVelocity();
    }

    @Override
    public void setVelocity(double velocity) {
        motor.setReference(velocity, ControlMode.ProfiledVelocity);
    }

    @Override
    public void setVoltage(double volts) {
        motor.setVoltage(volts);
    }

    @Override
    public void stop() {
        motor.stopMotor();
    }
}
```

### `RollerIOSim`
```java
class RollerIOSim implements RollerIO {
    // the simulated motor needs kV and kA in radians
    private final MarinersSimMotor motor = new MarinersSimMotor("Roller/Motor", DCMotor.getKrakenX60(1),
            KV / (2 * Math.PI), KA / (2 * Math.PI), 1, 1);

    RollerIOSim() {
        motor.setPIDF(GAINS);
        motor.setProfile(PROFILE);
    }

    // the methods are the same as in RollerIOReal
}
```

### `Roller`
```java
public class Roller extends SubsystemBase {
    private final RollerIO io;
    private final RollerInputsAutoLogged inputs = new RollerInputsAutoLogged();
    private final SysIdRoutine sysId;

    public Roller() {
        if (RobotBase.isReal()) io = new RollerIOReal();
        else if (ROBOT_TYPE == RobotType.REPLAY) io = new RollerIO() {};
        else io = new RollerIOSim();

        sysId = new SysIdRoutine(
                new SysIdRoutine.Config(null, null, null,
                        state -> Logger.recordOutput("SysIDStates/Roller", state.toString())),
                new SysIdRoutine.Mechanism(voltage -> io.setVoltage(voltage.in(Units.Volts)),
                        null, // AdvantageKit already logs the motor
                        this));
    }

    @Override
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs(getName(), inputs);
    }

    /** Spins until the command ends, and then stops. */
    public Command spinAt(double velocity) {
        return runEnd(() -> io.setVelocity(velocity), io::stop).withName("Spin At " + velocity);
    }

    public Command sysIdDynamic(SysIdRoutine.Direction direction) {
        return sysId.dynamic(direction); // and the same with quasistatic
    }

    /** @return the measured speed in rotations per second */
    public double getVelocity() {
        return inputs.velocity;
    }
}
```

### `RollerTest`
```java
class RollerTest extends SimTest {
    private Roller roller;

    @BeforeEach
    void createRoller() {
        roller = new Roller();
    }

    @Test
    void reachesTheSpeedAndStopsWhenTheCommandEnds() {
        Command spin = roller.spinAt(50);

        CommandScheduler.getInstance().schedule(spin);
        step(2);
        assertEquals(50, roller.getVelocity(), 1);

        CommandScheduler.getInstance().cancel(spin);
        step(2);
        assertEquals(0, roller.getVelocity(), 0.5);
    }
}
```

## Commands
Create commands with methods in the subsystem, such as `roller.spinAt(50)`. Subsystems should not change
each other. Combine them in `RobotContainer`, or in `frc/robot/commands` when the logic is long:

```java
// spin the roller, and start the other mechanism only when the roller is fast enough
roller.spinAt(50).alongWith(Commands.waitUntil(() -> roller.getVelocity() > 49).andThen(other.run()));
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
        super(Models.angularPositionFromSysId(KV / (2 * Math.PI), KA / (2 * Math.PI)),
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
