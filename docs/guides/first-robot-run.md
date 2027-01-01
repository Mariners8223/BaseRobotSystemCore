# First run on the real robot

The tests can't check wiring, inversion, encoder offsets or real gains. Go in this order after a new robot,
new wiring, or a change in the motor library. **A person does this, not an agent.**

## Before enabling
- [ ] `.\gradlew build` passes
- [ ] The roboRIO has the 2026 image, and the driver station is the 2026 version
- [ ] A USB drive (FAT32) is in the roboRIO. Without one there is no log file
- [ ] Wheels off the ground, nobody touching the robot, one person ready to disable
- [ ] Every CAN device shows up in Phoenix Tuner, with the IDs from `DevBotConstants` and `DriveBaseConstants`
- [ ] No errors in the driver station

## Disabled
- [ ] Turn each wheel by hand, counter-clockwise seen from above: its angle in AdvantageScope goes up
- [ ] Point all wheels forward: all four angles are about 0
- [ ] Roll each wheel forward: its drive position goes up
- [ ] Turn the robot left: the heading goes up. On a flat floor, pitch and roll are about 0

## Enabled, wheels off the ground
- [ ] Stick a little forward: all wheels point forward and spin in the same direction
- [ ] Stick left, then turn: the wheels go to the right angle without shaking
- [ ] Let go of the sticks: the wheels stop. Disable: everything stops
- [ ] Driving is at full speed with R2 released, and slows down while you press it

## On the ground, slowly
- [ ] Press Options while the robot faces away from the driver
- [ ] Forward on the stick drives away from the driver, for the **red and the blue** alliance
- [ ] Turn 90 degrees and check forward again
- [ ] Drive 3 meters by a tape measure: the pose moved about 3 meters

If one of these is wrong, stop and fix it before going on. Save the log: it shows an agent what happened.
