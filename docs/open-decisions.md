# Open decisions

Things the team has to decide. They are known, so there is no need to report them again. Delete a line when it is
decided.

## Needs a fix together with the motor control branch
- **TalonFX gains with `ControllerLocation.MOTOR` are divided by 12**, although Phoenix already takes volts. The
  real drive motors get 1/12 of the kP in `DevBotConstants`, and the simulation gets all of it.
  `motion-magic-test-flywheel` fixes it (commit `397d97a`): it removes `/ 12` in `MarinersTalonFX.setPIDFMotor`
  and changes the drive kP from 50 to 4.17. Both have to change **together**. Removing only `/ 12` makes the
  real drive 12 times more aggressive.

## Driving
- `DriveBaseSYSID` turns the wheels around for reverse tests, so the robot drives the same way in both
  directions, and voltage is applied while the wheels still turn. Is that on purpose?
- After a restart in the middle of a match, the robot assumes it faces away from the driver. Keep the angle of
  the Pigeon instead?
- R2 slows `DriveCommand` down to 50% and `AimDriving` to 10%. Should they be the same?
- There is no autonomous command or chooser yet.

## Motors
- `setCurrentLimits(limit, threshold)` means stator and supply limit on a TalonFX, but smart limit and hard
  cutoff on a Spark.
- `setMotorInverted(true)` is already the default of a TalonFX, so only `false` flips it. On a Spark, `true` flips it.
- The third argument of `setReference` is called `arbitraryFeedForward`, but it is an acceleration.
- With `MOTOR`, a TalonFX ignores an external encoder from `setMeasurements`.
- Spark control on the motor was never tested on a real Spark.

## Vision
- The comment on `POINTING_OUT_CAMERA` says it points backwards, but its yaw is 0. Measure it on the robot.
