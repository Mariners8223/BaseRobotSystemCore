# Systemcore chassis test

Everything to check when the Systemcore arrives, on a chassis with only the swerve, the gyro and the controller.
**A person does this, not an agent.** Go in order. If a test fails, stop and fix it before going on.

The numbers marked with * are our starting guesses. Change them here once we know what is normal.
Names like `Gyro/Angle` are what to look for in AdvantageScope. `DriveBase/...` is inside `RealOutputs`.
Logged angles are in radians: 90 degrees is 1.57 and 180 degrees is 3.14. `Gyro/Pitch` and `Gyro/Roll` are in degrees.

## 1. Before the Systemcore arrives
- [ ] `.\gradlew build` passes
- [ ] Get a USB drive for the Systemcore. The robot saves its logs to it (`/U/logs`), and **without it no log is saved**
- [ ] Put the chassis on blocks, so no wheel touches anything

## 2. Wiring and CAN, robot disabled
- [ ] Every CAN device is wired to port **S0**. The code looks only there (`CanConfig.DEFAULT_PORT`)
- [ ] With the power off, there are about 60 ohms between CAN high and CAN low. About 120 means that a terminator is
      missing. Check in the Systemcore manual if it has one inside
- [ ] Phoenix Tuner shows these 13 devices, with no duplicate IDs and with firmware for 2027:

| Module | Drive motor | Steer motor | Encoder |
|---|---|---|---|
| Front left | 60 | 5 | 9 |
| Front right | 7 | 4 | 11 |
| Back left | 32 | 12 | 14 |
| Back right | 33 | 22 | 50 |

Gyro (Pigeon): 2

- [ ] Blink each device from Tuner: the one that blinks is where the table says it is

## 3. Systemcore and code
- [ ] `http://robot.local` opens the Systemcore dashboard. Over USB on Windows, `172.26.0.1` also works
- [ ] The team number there is 8223
- [ ] `.\gradlew deploy` works over USB, and then over the radio
- [ ] The driver station shows communication, robot code and the controller
- [ ] No errors in the driver station for one minute
- [ ] Turn the power off and on: the code starts by itself. Write down how long it takes
- [ ] The dashboard shows less than 80%* use of CAN S0
- [ ] `FullCycleMS` (search for it) stays under 20. Single jumps in the first seconds are fine
- [ ] Elastic shows the field and the gyro. The camera, battery, velocity and chooser widgets stay empty for now
- [ ] The USB drive has a log that opens in AdvantageScope

## 4. Sensors, robot disabled
- [ ] `SwerveModule/<module>/MagentHleath` (spelled like that) is `Magnet_Green` for all four modules
- [ ] Point all wheels forward: all four angles in `DriveBase/CurrentStates` are within 2 degrees* of 0.
      180 means that the wheel is backwards
- [ ] Turn each wheel by hand, counter-clockwise seen from above: the angle of **that** module goes up
- [ ] Roll each wheel forward one full turn: `DrivePositionMeters` of **that** module goes up by about 0.32
- [ ] Turn the wheels to random angles and turn the power off and on: the angles are still right
- [ ] Turn the robot left by 90 degrees: `Gyro/Angle` goes up by 90 degrees
- [ ] On a flat floor, `Gyro/Pitch` and `Gyro/Roll` are within 2 degrees* of 0
- [ ] Leave the robot still for 5 minutes: `Gyro/Angle` changes by less than 1 degree*

## 5. Enabled, on blocks
One person holds the laptop, ready to disable. Nobody touches the robot.

- [ ] Press Options while disabled, so forward on the stick is forward for the robot
- [ ] Enable without touching the sticks: the wheels may turn to point forward, then stay still. If a wheel
      shakes or keeps spinning, **disable**: its steer inversion or offset is wrong
- [ ] Left stick a little forward: all wheels point forward and roll forward
- [ ] Left stick left: all wheels point sideways and roll to the left
- [ ] Right stick left: the wheels form a circle that would turn the robot left
- [ ] Move the left stick in slow circles: the angles in `DriveBase/CurrentStates` follow the ones in
      `DriveBase/targetStates` without shaking
- [ ] Left stick fully forward: each drive motor's `Velocity` reaches 3 m/s, within 0.15*. -3 is also
      fine when the wheel angle is 180 degrees
- [ ] Hold R2 completely: the wheels slow down to 1.5 m/s
- [ ] Let go of the sticks: the wheels stop

## 6. Safety, on blocks
Do each one while the wheels spin slowly. The wheels have to stop every time.

- [ ] Disable
- [ ] Unplug the controller. Plug it in again: it still works
- [ ] Disconnect the laptop from the robot. Connect again: the robot stays disabled until somebody enables it
- [ ] Emergency stop, last, because the robot has to be restarted after it

## 7. On the ground, slowly
Lots of space, and somebody ready to disable.

- [ ] With the robot facing away from the driver, press Options: the heading in `DriveBase/estimatedPose` is 0 for
      red and 180 for blue
- [ ] Forward drives away from the driver, left drives left, right stick left turns left. Check with the driver
      station on **red**, and again on **blue**
- [ ] Turn the robot 90 degrees: forward still drives away from the driver
- [ ] Drive forward while turning: the robot keeps going in a straight line
- [ ] Put the robot sideways and press Options: that direction is now forward. Then fix it again

## 8. Accuracy
- [ ] Drive 5 meters straight by a tape measure: `DriveBase/estimatedPose` moved 5 meters, within 0.1*.
      If it is always wrong by the same percentage, set `WHEEL_RADIUS_METERS` to: old radius x real distance / measured distance
- [ ] In the same drive, the robot turned less than 3 degrees* by itself
- [ ] Turn 10 full turns left and stop at the same mark: the heading is within 5 degrees* of where it started
- [ ] Mark the robot's place on the floor and write down its pose. Drive around for a minute without hitting anything
      and go back to the mark: the pose is within 0.2 meters* of what you wrote

## 9. Driving hard
Only after everything above passes.

- [ ] Full speed, then let go: it stops straight and doesn't tip. Write down the stopping distance
- [ ] Change direction quickly at full speed: no wheel shakes, and `Velocity` follows `Setpoint` in all four drive motors
- [ ] Drive and turn normally: `DriveBase/Odometry Trust/Skid Detected` and `Collision Detected` stay false.
      If not, raise `SKID_THRESHOLD_MPS` or `COLLISION_THRESHOLD_G` above the values you see.
      If skid is true in every turn, even a slow one, check the gyro direction and the module order first
- [ ] Push the robot hard by hand while it is disabled: `Acceleration G` jumps
- [ ] `SystemStats/Faults/Brownout` stays false with a full battery
- [ ] Drive for 10 minutes without a break:
  - [ ] `SystemStats/FaultCounts/CANBusDown` doesn't go up, and no device disconnects
  - [ ] `FullCycleMS` still stays under 20
  - [ ] The four drive motors have about the same `Temperature` and `CurrentOutput`. One that is much higher
        usually has a mechanical problem
  - [ ] No loose screws, wheels or connectors afterwards

## Write down
| What | Result |
|---|---|
| Date, and who tested | |
| Systemcore OS version and device firmware | |
| Time from power on until the code runs | |
| CAN S0 use | |
| Usual and highest `FullCycleMS` | |
| Distance in the 5 meter test | |
| Heading error after 10 turns | |
| Highest `Skid Deviation mps` and `Acceleration G` in normal driving | |
| Highest drive motor temperature after 10 minutes | |

Keep the logs from the USB drive. They show an agent what happened if something failed.

## Not tested here
- Cameras, and correcting the pose with them
- `AimDriving`, `MinorAdjust` and `DriveBaseSYSID`: no button starts them yet
- Autonomous: there is no autonomous command yet
