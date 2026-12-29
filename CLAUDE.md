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
- Simulate: `.\gradlew simulateJava`
- Deploy: `.\gradlew deploy` puts code on a real robot. Only run it when asked.

## Layout
- `frc/robot/subsystems`, `frc/robot/commands`: robot code
- `frc/util`: reusable code
- `frc/util/MarinersController`: our motor library. Use it instead of using TalonFX or Spark
  objects directly in subsystems.
- `frc/pathplanner` and `VisionIOPhoton` only compile when their vendordep is installed
  (see `build.gradle`).

## Conventions
- Hardware goes behind an IO class with real, sim and replay versions. Copy the pattern in
  `SwerveModule` / `SwerveModuleIO`.
- Log inputs with AdvantageKit: `@AutoLog` and `Logger.processInputs`.
- Motor position is in rotations and velocity in rotations per SECOND, after the gear ratio.
  Convert RPM first. Drive motors use meters and meters per second.
- CAN devices use `CanConfig.DEFAULT_PORT` unless given another port.

## Easy to get wrong
- WPILib 2027 uses `org.wpilib.*`, not `edu.wpi.first.*`. Most online examples are older, so
  check the API before copying one.
- Since 2027, field (0,0) is the center and +X points at the blue wall. Convert old positions
  with `FieldConstants.fromBlueCorner`.
