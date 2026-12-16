USB COMBINED MOVEMENT TEST

Open EV3_USB_Combined.ev3. Select and download USB_Combined_Test.
Close EV3-G, keep USB slack, start the program on the brick, and verify
stationary balance. Physically stop the program if behavior is unexpected.
Use your existing working usbBrickIO object (io); do not open two USB clients.

MATLAB: put both .m files in your current folder. Run:
  ev3DriveCombinedUSB(io, 0, 0)
  ev3DriveCombinedUSB(io, 10, 0)
  ev3DriveCombinedUSB(io, 0, 10)
  ev3DriveCombinedUSB(io, 10, 5)
Or run testCombinedUSB(io) for interactive tests. Pass false as the last
argument if that was your successful mailbox encoding convention.

The new drive loop waits for DRV_SPEED, displays it in the first row,
waits for DRV_STEER, displays it in another row, limits both to +/-20,
then calls the original Move block for 1 second and resets to Move(0,0).
If only the speed message arrives, the robot stays at zero movement
reference while waiting for steering. The two messages are not atomic;
if one is missed or the sequence gets out of sync, stop and restart the
brick program before testing again. Do not send commands rapidly or use
the old encoded MOVE function. These tests are not continuous control.
The zero command is not an immediate interrupt or hardware emergency stop.

The original Balance Loop, initialization, constants, My Blocks and
existing diagnostic programs are unchanged. Archive and new wire endpoint
checks passed; the new program has not been compiled or hardware-tested.
