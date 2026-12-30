# Season base: ready to fork, easy for agents

Status: **approved 2026-12-30**, with these changes from the team:
- The 3000 motor test is removed.
- `//fix:` comments are removed. If one describes something that still needs fixing, it gets fixed.
- PathPlanner and PhotonLib code is ignored, because they aren't released yet. There is no guide for them, and
  `frc/pathplanner` and `VisionIOPhoton` are left as they are.
- The whole plan runs without stopping. Clear bugs from the review are fixed. Choices about how the robot should
  behave are listed for the team instead.

## Why
We fork this repo when the 2027 season starts. On that day it should already drive, and both students and
agents should be able to add a mechanism quickly without breaking what works.

**Done means:**
1. In simulation, the robot drives with a DualSense controller for both alliances.
2. `.\gradlew build` runs tests that fail when driving, motor control or vision filtering breaks.
3. The confirmed bugs from the review are fixed.
4. A fresh agent can add a subsystem that follows our conventions, using only this repo.

Simulation can't prove that the real robot works. The last piece is a checklist for you to run on it.

## What is there today
From reading the code and running the build. The simulator has not been run.

- The build passes, but there are no tests.
- `RobotContainer` never creates `DriveBase` or the drive commands. It only creates the motor test subsystem.
- **Motors get no output in normal use.** In `MarinersController.runController()` the closing brace of
  `if (isRunningPIDTuning && ...)` is in the wrong place, so the whole controller only runs during PID tuning
  on the motor. It came from commit `c094502` and entered this branch with the merge `9c02093`.
  Swerve can't drive, in simulation or on the robot, until this is fixed.
- **Holding L1 should crash the robot code.** `testIOReal` asks for `ProfiledVelocity` but never sets a
  profile, and the library throws an error in that case. If both bugs were fixed, L1 would ask for 3000
  rotations per *second*, because the RPM is never converted.
- `Vision` needs a camera class. The only one, `VisionIOPhoton`, isn't compiled without PhotonLib.
- About 150 `//fix:` comment lines keep old versions of the code next to the live code.

## Approaches
| Approach | Trade-off |
|---|---|
| Report first, then fix | Most control for you, but fixes have no tests behind them |
| Agent setup first | Useful soonest, but describes code that is about to change |
| **Safety net first (picked)** | Fixes get checked by tests, but the full review report comes later |
| Rebuild on a template | Cleanest, but risky this close to the season |

Picked with the **medium** agent setup: clean code, tests, an example to copy and short guides.

## The work
Everything goes on a new branch, `season-base-prep`, made from `Systemcore`, in small commits. You merge it.

### A. Safety net
1. Write a test that shows the motor bug, then fix the brace.
2. Create `DriveBase` in `RobotContainer`, with `DriveCommand` as its default command.
   Left stick moves, right stick turns, R2 slows down (as `DriveCommand` already does), and Options resets the
   direction.
3. Remove the 3000 motor test: its buttons and `testCommand`. The rest of the test code becomes the example in part C.
4. Add tests, using WPILib's simulated clock so they are fast and give the same result every time:

| Test | Catches |
|---|---|
| The robot program starts in simulation | Crashes on startup |
| A simulated motor reaches a speed and a position, and stops when disabled | Broken motor control |
| Asking for 1 m/s forward moves the robot forward by the right distance | Broken driving or odometry |
| Stick forward drives away from the driver, for red and for blue | Reversed field-relative driving |
| Vision rejects bad frames (tilted, spinning, off the field) and accepts good ones, with a fake camera | Broken vision filtering |
| `fromBlueCorner` and the feedforward math | Wrong coordinates or units |

The tests work because of our **IO pattern**: `SwerveModule` only knows `SwerveModuleIO`, so a test can use
`SwerveModuleIOSIM` in place of real motors. In the same way, a fake `VisionIO` can stand in for a camera.

### B. Review and fixes
1. Three read-only agents review driving, vision, and the motor library.
2. Every finding is checked against the code before you see it.
3. Clear bugs are fixed, with a test when simulation can show the bug. Behavior choices are listed for the team.

### C. Agent setup
1. **Clean comments:** delete the old code in `//fix:` comments (Git keeps it) and keep the useful reasons as
   short normal comments. No behavior changes in these commits.
2. **Example to copy:** turn `TestForPidAndFF` into `ExampleFlywheel`, with real, sim and replay IO, correct
   units, SysId and a test. It is not connected to any button.
3. **Guides** in `docs/guides/`, one page each, for students and agents:
   - add a subsystem
   - tune a motor
   - start a new season (field size, AprilTag layout, robot constants)
   - first run on the real robot (the checklist)
4. **`CLAUDE.md`:** link the guides and add the rule "run the tests before saying it works". It stays short
   and has nothing specific to one PC.

### D. Final check
A fresh agent gets a copy of the repo and one task: "add an intake subsystem". Where it gets stuck or breaks a
convention, we fix the guides. The intake itself is thrown away.

## Who does what
One agent (this session) writes all the code. Four small agents help: three reviewers and the final check.

## Not included
- Commands V3, a new swerve template, or custom agents and automatic hooks
- Tuning real motors, or changing `DevBotConstants` values
- 2027 game code, or the 2027 field before WPILib has it
- Connecting `Vision` in `RobotContainer` before PhotonLib works with our WPILib version
- Deploying to a robot
- Moving the SysId and PID logs (about 124 MB, copied into every fork)

## Risks
- **Fixing the brace makes motors move again.** The first real run needs the wheels off the ground. This is the
  first item on the checklist.
- **Driving in simulation may show more motor library bugs.** Anything that blocks driving is fixed in part A.
  The rest goes into the review list.
- **WPILib, AdvantageKit, Phoenix and REVLib are betas.** Updates can break the build. The tests will help show
  what changed.

## Calls made
1. Motor control is part of this work, because swerve can't drive without the brace fix.
2. The L1 and triangle test buttons are removed.
3. Options is the button that resets the direction.
4. Old code in comments is deleted.
5. The motor test subsystem becomes the example.
