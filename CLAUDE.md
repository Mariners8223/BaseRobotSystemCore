# Mariners 8223 – base robot code

The 2026 version of our base code. Java, command-based, WPILib 2026 on the roboRIO.
It was made from the `Systemcore` branch of the base repo (WPILib 2027), so the two look almost the same. Code that is
copied between them needs the changes in "Different from the 2027 code" below.
Keep changes here reusable. Season-specific code belongs in that season's fork.

When you write code, We like when you occasionally explain the programming patterns you use with examples and context from what youre building for me.

## Commands V2
WPILib 2026 only has Commands V2. Import from `edu.wpi.first.wpilibj2.command`. The vendordep is
`vendordeps/WPILibNewCommands.json`. Examples with Commands V3 are for 2027 and don't work here.

## Build commands (Windows; use the WPILib 2026 JDK, Java 17, in `C:\Users\Public\wpilib\2026\jdk`)
- Compile: `.\gradlew compileJava`
- Build and run tests: `.\gradlew build`
- Run the tests: `.\gradlew test`. One class: `.\gradlew test --tests "*DriveBaseTest"`
- Simulate: `.\gradlew simulateJava`
- Deploy: `.\gradlew deploy` puts code on a real robot. Only run it when asked.

## Before you say it works
Run `.\gradlew build` and read the result. New behavior needs a test, and a bug fix needs a test that failed before
the fix. Tests extend `frc.SimTest`, which simulates the robot and only moves time in `step(seconds)`.
Simulation can't check wiring, inversion or real gains, so say what still has to be tried on the robot.

## Guides
Read the one that fits before you start:
- `docs/guides/add-a-subsystem.md`
- `docs/guides/tune-a-motor.md`
- `docs/guides/start-a-new-season.md`
- `docs/guides/first-robot-run.md`: a checklist for people
- `docs/open-decisions.md`: known behavior that the team accepted, and what is still open

## Layout
- `frc/robot/RobotContainer`: creates the subsystems and connects the buttons
- `frc/robot/subsystems`, `frc/robot/commands`: robot code
- `frc/robot/subsystems/ExampleFlywheel`: the example to copy for a new mechanism. Not connected to the robot
- `frc/util`: reusable code
- `frc/util/MarinersController`: our motor library. Use it instead of using TalonFX or Spark
  objects directly in subsystems.
- `frc/pathplanner` and `Vision`: they compile, but aren't connected in `RobotContainer` yet

## Conventions
- Hardware goes behind an IO class with real, sim and replay versions. Copy the pattern in
  `ExampleFlywheel`.
- Log inputs with AdvantageKit: `@AutoLog` and `Logger.processInputs`.
- Motor position is in rotations and velocity in rotations per SECOND, after the gear ratio.
  Convert RPM first. Drive motors use meters and meters per second.
- Every command that moves something has to stop it when it ends. Motors keep their last reference.
- CTRE devices use `CanConfig.DEFAULT_BUS` unless given another bus. REV devices only work on the roboRIO bus.

## Easy to get wrong
- Field (0,0) is the corner of the blue wall and +X points at the red wall, so the driving of **red** drivers is
  flipped.
- The driver's direction depends on the alliance. Call `Robot.isRedAlliance()` every time and don't save the
  result, because it can change after startup.
- For field-relative code use `DriveBase.getHeading()`. `getRotation2d()` is the raw gyro.
- The controller has no deadband of its own. Use `MathUtil.applyDeadband` on sticks.
- `Alert` only works on the main thread, and the motor loop runs on another one. Inside `MarinersController` use
  `reportError`, which waits for the main thread.

## Different from the 2027 code
| | Here (2026) | `Systemcore` branch (2027) |
|---|---|---|
| Packages | `edu.wpi.first.*` | `org.wpilib.*` |
| Java | 17 (no `Math.clamp`, use `MathUtil.clamp`) | 25 |
| Field (0,0) | corner of the blue wall, +X to the red wall | center, +X to the blue wall |
| Drivers that are flipped | red | blue |
| Chassis speeds | `ChassisSpeeds`, `vxMetersPerSecond` | `ChassisVelocities`, `vx` |
| Swerve states | `optimize`, `cosineScale` and `desaturateWheelSpeeds` change the object | they return a new one |
| Dashboard | `SmartDashboard` | `Telemetry`, `Tunables` |
| CAN | one bus, or a CANivore | ports `CAN_S0` and up |
