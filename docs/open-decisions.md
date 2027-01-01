# Known behavior

## Accepted by the team (2026-12-30)
These are known and stay as they are. Don't report or change them unless someone asks.

**Driving**
- `DriveBaseSYSID` turns the wheels around for reverse tests, so the robot drives the same way in both
  directions, and voltage is applied while the wheels still turn.
- After a restart in the middle of a match, the robot assumes it faces away from the driver. Press Options while it
  faces away to correct it.
- R2 slows `DriveCommand` down to 50% and `AimDriving` to 10%.

**Motors**
- `setCurrentLimits(limit, threshold)` means stator and supply limit on a TalonFX, but smart limit and hard
  cutoff on a Spark.
- `setMotorInverted(true)` is already the default of a TalonFX, so only `false` flips it. On a Spark, `true` flips it.
- The third argument of `setReference` is called `arbitraryFeedForward`, but it is an acceleration.
- With `MOTOR`, a TalonFX ignores an external encoder from `setMeasurements`.

## Still open
Delete a line when it is done.
- Measure `POINTING_OUT_CAMERA` on the robot: its comment says it points backwards, but its yaw is 0.
- Spark control on the motor was never tested on a real Spark.
- Check that a Spark keeps its settings when only the motor loses power: simulation can't do that. They are saved once, when the robot is first disabled after startup.
- There is no autonomous command or chooser yet.
- PhotonVision and PathPlanner need their 2027 libraries. Until then the cameras don't work.
