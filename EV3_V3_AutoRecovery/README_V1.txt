EV3 SELF-BALANCING ROBOT | VERSION 1 HIGH-SPEED EXPERIMENT
USB manual motion, adjustable speed and steering, continuous reference refresh
==========================================================================

QUICK START
1. Extract the entire folder. Keep your original working project as a backup.
2. Open EV3_HighSpeed_Continuous.ev3 with the LEGO EV3-G editor. Select program tab
   USB_HS_Continuous (NOT USB_V1_Continuous, USB_Combined_Test or a diagnostic).
   DOWNLOAD this new program tab; just changing the MATLAB files is insufficient.
   The original +/-50 USB_V1_Continuous is still included as a known baseline.
3. Check that the diagram contains the original Balance Loop, V1 Speed Listener,
   V1 Steering Listener, and V1 Motion Watchdog. Check wires and compile/download.
4. Close LEGO editor. Start USB_HS_Continuous on the brick manually; hold it upright
   during its normal calibration. Verify it balances in place. Keep USB cable slack.
5. In MATLAB select this folder. Close other MATLAB GUIs and USB clients. Reuse
   the previously working low-level USB object; do NOT create a second one.
   If you need a new connection, use your proven constructor, e.g.:
       io = usbBrickIO('debug', true);
   If your installed toolbox used usbBrickIO(1), keep using that constructor.
6. Run testEV3V1Offline (no hardware required). Optional preview: EV3V1Controller()
   is explicitly simulation only. Close the preview before opening the real GUI.
7. Complete the hardware acceptance tests below BEFORE enabling the GUI.
8. Launch real GUI: EV3V1Controller(io);
   If your previous working sender used includeNull=false, use
   EV3V1Controller(io,false) and pass false to CLI functions as their last argument.
9. Press ENABLE CONTROL. Select a direction. The default speed and steer magnitude
   is 10 each. STOP / BALANCE (or Esc) requests zero, not motor shutdown.
   Close the GUI before sending standalone commands.

CONTINUOUS CONTROL
- A direction button latches motion until STOP, disarm, close, fault, or the selected
  run limit. Default 10 seconds, selectable 1-30 seconds. Click again to renew.
- WASD/arrows request motion while held (keyboard focus affects delivery); release
  requests zero. A run limit protects against lost key-release events; the GUI is
  not a certified dead-man switch. Click STOP if in doubt. Keep focus on the GUI.
- Sliders adjust magnitude while moving. Positive speed is forward according to
  the previous tests; positive steering is the assumed right turn. Confirm both.
- Experimental limits: speed +/-150, steering +/-30, both host and brick.
  Begin at 5-10. These are command ceilings, not proven safe speeds. Do not
  treat values as measured speeds or wheel angles. A command of 150 is not 150 cm/s or 150 percent motor power.
- Heartbeats send the two numeric references about every 0.20 s plus callback
  execution time. There is NO one-second pulse and no zero between heartbeats.
  The GUI sends idle zero pairs as well. A delayed (>0.8 s) host heartbeat disarms.
- Two independent mailbox listeners (V1_SPEED / V1_STEER) store bounded values
  and reset timers 6 / 7 respectively. A single motion loop runs about every 50 ms
  plus block time, calls original Move with the latest references ONLY if both
  timers are younger than 0.8 s; otherwise calls Move(0,0). Timer 8 belongs to the
  original balance loop and is unchanged. No direct motor power commands.
- The two axes are separate messages, not an atomic pair: a brief mixed-reference
  transient is possible. No application ACK or robot telemetry exists in V1.
  A USB write only confirms the host write call; the GUI explicitly labels this.
  USB bandwidth, scheduling and watchdog time are not measured guarantees.
- Loss of USB should return to zero movement reference, NOT disable balancing.
  Zero reference is not a hardware emergency stop and does not guarantee a fixed
  stopping distance. Use the brick Back button / physical support if needed.
- If GUI faults, it stops transmission and disarms; stop the brick, reset USB,
  restart the brick and reopen the GUI. Do not let it auto-resume after a failure.

HARDWARE ACCEPTANCE TESTS (supervised, open area, low speed, ready to catch robot)
The new project was structurally checked, not compiled in LEGO EV3-G or run on a
physical brick by its author. Do not proceed to full-speed use without tests.
A. Balance with USB_HS_Continuous and no host commands for at least 5 seconds.
B. Open only one USB connection. Send zero:
       ev3V1Send(io,0,0);
C. Test continuous forward and backward separately (wait to stabilize each time):
       ev3V1DriveFor(io,5,0,3);
       ev3V1DriveFor(io,-5,0,3);
D. Test turning and a curve, at low magnitude:
       ev3V1DriveFor(io,0,5,3);
       ev3V1DriveFor(io,0,-5,3);
       ev3V1DriveFor(io,5,3,3);
E. Watchdog verification: at low speed send a SINGLE nonzero pair, not a loop:
       ev3V1Send(io,5,0);
   It must return toward stationary balance after roughly 0.8 s plus loop time.
   Then send zeros. If it continues driving, stop physically and fix watchdog.
F. Confirm repeated identical values keep driving for the entire test duration.
   If they do not, check the two listener Wait blocks are Messaging Update Numeric
   (not Change) with exactly V1_SPEED and V1_STEER, and check the watchdog timers.
G. Test a missing axis at low speed using GUI disconnected. After both references
   have expired, sending one axis alone must not produce sustained motion. Use
   this standalone test for speed-only packets (stop on brick if unexpected):
       for k=1:6
           io.write(ev3V1Packet('V1_SPEED',5,k,true)); pause(0.25);
       end
       ev3V1Send(io,0,0);
   Use false instead of true only if your verified packet convention used false.
H. Test the GUI Stop button, disarm, run limit and close. Finally test USB-loss
   timeout at speed 5, with a second person holding cable slack and ready to stop
   the program; don't pull a moving robot or connector. If a timeout fails, stop
   using continuous mode until corrected.
I. High-speed acceptance (EXPERIMENTAL ONLY):
   First reproduce the previously tested maximum 50. With steering zero and
   the GUI closed, test one brief run at a time (open clear floor, cable slack,
   supervised). For example:
       ev3V1DriveFor(io,50,0,1);
       ev3V1DriveFor(io,60,0,1);
       ev3V1DriveFor(io,75,0,1);
   Wait until the robot has settled between runs. Increase further in small
   steps only if it remains stable and stops as expected. 100 and 150 are
   available references, NOT demonstrated operating speeds. Do not jump to
   the maximum or combine high speed with sharp turns. Stop immediately
   if the robot oscillates, saturates, falls, or pulls the cable.
   The original USB_V1_Continuous remains inside the project at +/-50.
   Roll back by selecting it and using the original normal V1 package.

IF IT DOES NOT MOVE
- Confirm correct program tab USB_HS_Continuous, correct files on MATLAB path,
  and both mailbox titles. Old ev3DriveCombinedUSB uses DRV_SPEED / DRV_STEER and
  will not operate this version. Old ev3MoveUSB uses MOVE and is also incompatible.
- If USB reports a write error, stop the robot, close the GUI, close LEGO editor,
  release the old io object and reconnect. Do not open multiple clients.
- If the V1 program does not compile, keep the proven original combined program.
  Inspect editor errors rather than changing the balance controller. The generated
  native project uses existing block definitions and local wire references, but
  proprietary compilation cannot be validated outside the LEGO editor here.
- If the program balances but V1 motion is not received, temporarily display each
  received number after its Wait block in a COPY of the project, or use the older
  Communication_test to check the known mailbox transport. Verify timers 6 and 7
  are reset only after their respective numeric messages. Remove displays from the
  production listeners after diagnosis to minimize overhead.

FILES
EV3_HighSpeed_Continuous.ev3  Native EV3-G project with all former programs preserved.
EV3V1Controller.m      Standalone MATLAB GUI, no App Designer file required.
ev3V1Limits.m          Shared experimental speed/steering ceiling (150/30).
ev3V1Send.m            Low-level public movement API; one pair per call.
ev3V1Packet.m          Shared binary mailbox encoder, offline-testable.
ev3V1DriveFor.m        Bounded continuous drive helper; zero reference on cleanup.
testEV3V1Offline.m     MATLAB self-test using mock IO (not hardware).
EV3V1MockIO.m          Mock transport for offline checks.
README.txt             This guide.

VERSION ROADMAP
V1: manual control, embedded balancing, continuous motion and watchdog. No sensors
    beyond the existing gyro and encoder balancing inputs. No firmware changes.
V2: add ultrasonic and color sensing; object following, line following, obstacle
    detection. Reuse ev3V1Send() with regular refresh and separate safe-stop logic;
    do not run the GUI and autonomous controller simultaneously.
V3: mechanical self-righting / standing system, fall detection, recovery state
    machine and safe reinitialization. Requires a separate mechanical feasibility
    check and testing before attempting automated recovery. Not implemented here.

CREDIT / VALIDATION
Based on the user's tested USB_Combined_Test project and Laurens Valk's original
RobotSquare EV3 balancing controller (robotsquare.com/2014/07/01/tutorial-ev3-self-balancing-robot/).
All pre-existing programs and My Blocks are byte-identical to the supplied
working V1 archive. USB_HS_Continuous is a clone of USB_V1_Continuous with
only the V1 Speed Listener lower and upper limit changed (-50/+50 to -150/+150).
The project registration adds the new program. No gyroscope, balance gains,
watchdog, motor-power output, steering limit, or firmware changes were made.
XML, archive contents, duplication and limits were checked; MATLAB runtime and
proprietary EV3 compiler are not available here.
The included offline self-test is for local execution. Hardware tests above are
required. Follow RWTH Praktikum rules and keep the original firmware intact.
