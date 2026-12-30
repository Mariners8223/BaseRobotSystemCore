# Season Base Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** A base that drives in simulation, is covered by tests, and is easy for agents to extend.

**Architecture:** Tests run the real robot code on WPILib's simulated HAL with a paused clock (`SimHooks.stepTiming`).
Hardware is swapped through the existing IO classes. One session writes all the code.

**Tech Stack:** Java 25, WPILib 2027.1-1.0-beta, Commands V2, AdvantageKit, JUnit 5.

**Spec:** `docs/superpowers/specs/2026-12-30-season-base-design.md`

## Global Constraints
- Commands V2 only (`org.wpilib.command2`).
- Motor velocity is in rotations per second after the gear ratio. Drive motors use m/s.
- Do not touch `frc/pathplanner`, `VisionIOPhoton` or the values in `DevBotConstants`.
- Never deploy.
- Nothing specific to one PC in the repo.

## Review Focus
- Disabling in the middle of a move: motors stop, and don't resume the old target by themselves (Task 1).
- Unknown alliance at startup: field-relative driving is still not reversed (Task 3).
- Resetting the pose while the robot moves: the pose does not jump back (Task 3).
- A vision frame with no tags or no estimation type: ignored without a crash (Task 3).
- The controller is not plugged in: the robot stays still (Task 2).

## Tasks

### Task 1: Motor control works
**Files:** Create `src/test/java/frc/SimTest.java`, `src/test/java/frc/util/MarinersController/MarinersSimMotorTest.java`.
Modify `MarinersController.java`.
**Produces:** `abstract class SimTest` with `protected static void step(double seconds)` (runs the scheduler every 20 ms of
simulated time), `enable()`, `disable()`, `setAlliance(AllianceStationID)`.
- [ ] Tests `reachesVelocity`, `reachesPosition`, `stopsWhenDisabled`, `doesNotResumeAfterDisable` fail because output is 0
- [ ] Move the brace in `runController()`, the tests pass, commit

### Task 2: The robot drives
**Files:** Modify `RobotContainer.java`. Create `src/test/java/frc/robot/RobotContainerTest.java`. Delete `testCommand.java`.
- [ ] Test `drivesWithTheStick` and `staysStillWithoutController` through `RobotContainer`
- [ ] Create `DriveBase` with `DriveCommand` as the default command, `options()` runs `resetOnlyDirection()`, commit

### Task 3: Driving, vision and math tests
**Files:** Create `DriveBaseTest`, `DriveCommandTest`, `VisionTest`, `FieldConstantsTest`, `FFControllerTest` next to the
packages they test.
- [ ] Forward 1 m/s for 2 s moves about 2 m along the heading. Pose reset is kept
- [ ] Stick forward gives +X for red and unknown, and -X for blue
- [ ] Vision accepts a good frame and rejects tilted, spinning, off-field, no-tag and null-type frames
- [ ] `fromBlueCorner(0, 0, 0)` is the blue corner. FF is `kS*sign(v) + kV*v + kA*a`. Commit

### Task 4: Review and fixes
- [ ] Three read-only agents: driving, vision, motor library. Check each finding, fix clear bugs test-first, commit each

### Task 5: Comments
- [ ] Delete old code in `//fix:` comments, keep short reasons, no behavior change (compare the bytecode), commit

### Task 6: Example and guides
**Files:** `TestForPidAndFF/*` becomes `subsystems/ExampleFlywheel/*`. Create `docs/guides/{add-a-subsystem,tune-a-motor,start-a-new-season,first-robot-run}.md`.
Modify `CLAUDE.md`.
- [ ] `ExampleFlywheelTest.reachesSpeed`, real, sim and replay IO, commands made in the subsystem, commit
- [ ] Guides and `CLAUDE.md`, commit

### Task 7: Final check
- [ ] A fresh agent adds an intake in a copy. Fix what confused it. Full build, run the simulator, commit
