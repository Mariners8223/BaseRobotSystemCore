# Mariners 8223 – base robot code

Base code that we fork every season. Java, command-based (Commands V2), WPILib 2027 on Systemcore.
Keep changes here reusable. Season-specific code belongs in that season's fork.

When you write code, We like when you occasionally explain the programming patterns you use with examples and context from what youre building for me.

## Commands V2, not V3
We use WPILib **Commands V2**. Do not use Commands V3, and do not migrate code to it.
- Import from `org.wpilib.command2`. The vendordep is `vendordeps/CommandsV2.json`.
- WPILib 2027 has both versions, so check that docs and examples are for V2 before copying them.

## Build commands (Windows; use the WPILib 2027 JDK, Java 25)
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
- `frc/pathplanner` and `VisionIOPhoton` only compile when their vendordep is installed
  (see `build.gradle`).

## Conventions
- Hardware goes behind an IO class with real, sim and replay versions. Copy the pattern in
  `ExampleFlywheel`.
- Log inputs with AdvantageKit: `@AutoLog` and `Logger.processInputs`.
- Motor position is in rotations and velocity in rotations per SECOND, after the gear ratio.
  Convert RPM first. Drive motors use meters and meters per second.
- Every command that moves something has to stop it when it ends. Motors keep their last reference.
- Phoenix 6 devices go on `CanConfig.CTRE_PORT` (CAN_S2, CAN FD). Everything else goes on `CanConfig.CLASSIC_PORT`
  (CAN_S4, CAN 2.0), including PDH, PDP and pneumatics. A device without CAN FD can't share a bus with CAN FD.
- `Robot` turns CAN FD on first. Don't create a CAN device before it, for example in a static field.

## Easy to get wrong
- WPILib 2027 uses `org.wpilib.*`, not `edu.wpi.first.*`. Most online examples are older, so
  check the API before copying one.
- Since 2027, field (0,0) is the center and +X points at the blue wall. Convert old positions
  with `FieldConstants.fromBlueCorner`.
- The driver's direction depends on the alliance. Call `Robot.isBlueAlliance()` every time and don't save the
  result, because it can change after startup.
- For field-relative code use `DriveBase.getHeading()`. `getRotation2d()` is the raw gyro.
