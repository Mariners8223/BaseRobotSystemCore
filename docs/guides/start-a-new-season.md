# Start a new season

1. Fork the base repo. Season code goes in the fork. Fixes that every season needs go back to the base.
2. Run `.\gradlew build`. It has to pass before you change anything.
3. Update WPILib and the vendor libraries, and run it again.

Then update these, in this order:

| What | Where |
|---|---|
| Season field: length and width | `FieldConstants` in `Constants.java` |
| AprilTag layout (same field, Welded or AndyMark) | `FIELD_LAYOUT` in `VisionConstants.java` |
| Project name in the logs | `Logger.recordMetadata` in `Robot.java` |
| Robot size and gyro ID | `DriveBaseConstants.java` |
| Swerve motor IDs, encoder offsets, gear ratios, gains, max speed | `DevBotConstants.java` |
| Camera names and positions | `CameraConstants` in `VisionConstants.java` |
| CAN bus of the CTRE devices, if they are on a CANivore | `CanConfig.java` |
| Elastic dashboard | `src/main/deploy/ElasticLayout.json` |

Field positions: 0,0 is the corner of the blue wall, and +X points at the red wall. In the 2027 version of this code
it is the center of the field, so positions can't be copied between them without converting.

Next: [the first run on the real robot](first-robot-run.md).
