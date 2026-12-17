EV3 SELF-BALANCING ROBOT | VERSION 2 HIGH-SPEED EXPERIMENT (DARK GUI / RECOVERY)
===================================
USB sensor feedback / obstacle stop / bidirectional object following / line tracking
For the existing RWTH EV3 Toolbox and MATLAB R2020b or newer.

1. WHAT IS NEW?
----------------
V1 already keeps the robot upright on the EV3 brick and receives speed/steering
references over USB. V2 adds slower high-level sensor measurement and decision
logic on MATLAB. This high-speed package includes EV3_HighSpeed_Continuous.ev3.
Open it in LEGO EV3-G, DOWNLOAD the new USB_HS_Continuous tab and run it manually.
If you have already downloaded this same high-speed project from V1 HS, use that
same program; V1 HS and V2 HS share byte-identical brick projects.
The original USB_V1_Continuous remains at +/-50. USB_HS_Continuous changes only
the speed listener limit to +/-150; its balance and watchdog logic are identical.
No firmware update, Bluetooth, Simulink, Java or motor.start needed.

These experimental reference limits are not physically validated operating speeds.
Use the README_V1 acceptance tests first. Keep the regular V1 and V2 packages
as backups. Do NOT use hands as moving targets at experimental high speeds;
use a flat object held at a distance, keep the rear clear and supervise.

     EV3 ultrasonic & color sensor -> USB -> MATLAB decision logic
                                                |
                                                v
      EV3 balance loop <- V1 Move() <- USB numeric speed/steer references

Never run the V1 GUI and V2 GUI at the same time. The same applies to the LEGO
editor and other MATLAB USB clients. The sensor reader uses the low-level
usbBrickIO object, not the MathWorks legoev3 object or a second brick connection.

2. HARDWARE
-----------
Keep the exact working wheel, motor and gyro wiring from V1. Do not change
the gyro mode or connect other sensors on input 2.
Default V2 sensor assignment (change in ev3V2Config.m if necessary):
    Input 2: original gyro (unchanged)
    Input 3: LEGO EV3 color sensor, reflected-light mode
    Input 4: LEGO EV3 ultrasonic sensor, continuous distance in cm
Use the original EV3 sensors, not NXT/IR substitutes with different type IDs.
Mount color sensor downward, about 5-10 mm above the floor as a starting point,
and near the center, slightly ahead of the wheel axis so it can see the edge.
Ensure it cannot touch the ground as the robot tilts. Use a dark matte line on
a light matte surface. Mount the ultrasonic sensor facing forward, horizontal,
clear of other LEGO pieces, at a height where the target is detected.
Keep new mass centered, light, secure and close to the existing body. Retest
stationary balancing with both sensors installed before driving. No particular
wheel ratio or motor direction changes are required.

3. INSTALL AND CHECK (IN THIS ORDER)
------------------------------------
A. Extract this full folder. Open it as MATLAB Current Folder. Verify the RWTH
   toolbox is on the path (which usbBrickIO -all). Close any V1 GUI. Use ONE
   working io object or create it once as in V1:
       io = usbBrickIO('debug', true);
   If your original working constructor differs, keep that one.
B. Start USB_HS_Continuous manually on the brick; hold it upright and verify
   stationary balance. Close the LEGO editor. Keep the USB cable slack, floor
   clear, robot supported at first, second person ready to catch it.
C. Run the independent offline assertions:
       testEV3V2Offline
   This tests software only, never contacts the robot. It is included for local
   MATLAB execution; the author could not run MATLAB in the creation environment.
D. First check sensor reads with no movement:
       c = ev3V2Config();
       testEV3V2Sensors(io,'sonar',c);
       testEV3V2Sensors(io,'color',c);
       testEV3V2Sensors(io,'both',c);
   These print twenty measurements per call. For a single measurement:
       s = ev3V2Read(io,c,'both')
   Use 'sonar' or 'color' individually if only that sensor is connected.
   Move a flat object to known distances (e.g. 25, 40, 60 cm) and verify units.
   Move color sensor over black and white. Reflectance must go from low to
   high. If sensor initialization returns an invalid reading, allow the sensor
   to settle and restart the test. Do not proceed if reads are unreliable.
   If your tested V1 mailbox sender used includeNull=false, set:
       c.includeNull = false;
E. When sensor tests succeed, launch:
       EV3V2Controller(io,c);
   Initial Object following mode reads only the ultrasonic sensor, initially DISARMED.
   For color-only line mode, set c.initialMode='line'; c.lineGuard=false before
   starting the GUI (see calibration below; sonar is otherwise required).
   START AUTONOMOUS arms for 30 seconds by default (adjustable 1-120 seconds). STOP / BALANCE or Esc
   requests speed and steer zero. After automatic stop, you must arm again.
   Changing the mode also disarms. Close GUI before using command line or V1.

4. TEST EACH MODE
-----------------
A. OBSTACLE STOP
   Place a broad obstacle approximately 60 cm in front. Start the mode.
   Robot moves forward slowly, reduces forward reference near the obstacle and
   requests zero if distance <= 20 cm. It disarms and does not auto-resume.
   Test at low reference values; an object above/below the beam may be missed.
   A no-echo reading (approximately 255 cm) also stops; for this demo use a
   target/wall within reliable sensor range. Zero reference is NOT a physical
   brake or collision guarantee. Test actual stopping distance.

B. OBJECT FOLLOWING (adjustable, forward AND backward)
   Hold a broad flat target ahead, confirm that it produces a stable distance
   reading, and start with low speed. Move it slowly toward/away from the sensor.
   The controller drives forward when the target is farther than the chosen
   distance and backward when closer. Within the deadband it requests zero.
   There is no 20 cm cutoff in this mode. The cutoff still applies in Obstacle
   stop and guarded Line following. Invalid readings, no echo at ~255 cm,
   communication errors, timing faults and the run timer still stop/disarm.
   A single forward ultrasonic sensor cannot see behind the robot or determine
   the target bearing. Keep the rear area clear, keep hands away from wheels,
   and have supervision / immediate Stop available. At close range the sensor
   may no longer give a reliable echo. This is not a proximity safety system.

   LIVE GUI ADJUSTMENTS (slider or enter a value + Enter):
   Target distance (cm)    5-200; default 35 (desired gap)
   Speed limit             0-150 reference units; default 10
   Distance gain Kp        0-15 reference units/cm; default 0.4
   Deadband (cm)           0-15; default 3 (zero command near desired gap)
   Min. moving speed       0-150; default 0 (floor outside deadband, capped at max)
   Manual steering trim   -30..30; default 0 (only while moving)
   Steering limit          0-30; default 10 (clips manual trim and line steer)
   Run limit               1-120 seconds; default 30
   These controls remain editable while armed; change takes effect on next
   sensor/control update (slider release or numeric edit confirmation).
   Follow uses sign(e)*min(maxSpeed,max(minMovingSpeed,Kp*abs(e))) where
   e=measured-target, outside the symmetric deadband. Kp=0 disables following.
   A speed limit of 0 also disables following motion. Steering is manual trim,
   not automatic bearing tracking. The experimental brick and host limit is
   now +/-150 speed and +/-30 steering. Values are references, not measured motor power
   percentages or cm/s.
   Start at low values. Raising maxSpeed alone does not increase Kp*error;
   raise Kp gradually if correction is weak. If a static friction threshold
   is observed, increase Min. moving speed slowly, leaving it at zero if not
   necessary. A high minimum may cause overshoot/oscillation. A high speed
   limit does not guarantee that the robot will stay balanced.
   Example: target 30, measured 50, Kp=2 -> reference +40 (limit 50).
   At measured 10 -> -40. At target within 3 cm -> zero. A speed limit of
   150 only permits a larger command; it does not itself increase Kp * error.
   The GUI shows measured/target distance and actual references sent, not
   acknowledgment from the brick. Settings are session-local unless saved
   in the config script. Numerical upper limits match V1, not proven safe
   operating limits. At any unexpected movement press STOP and stop the brick.

C. LINE FOLLOWING
   Select Line following. Disarm. Bring sensor over the black strip and wait
   at least five fresh readings; press Capture black. Bring sensor over white,
   wait at least five readings and press Capture white. Captures use the median
   of the last five samples. White should be >= 10 percentage points above black.
   Alternatively supply c.black and c.white before opening GUI.
   Start on the EDGE of the black line, not in the middle of a wide solid line.
   Target reflection = (black+white)/2.
   Error e = 2*(reflection-target)/(white-black).
   Steering = lineSign*(Kp*e + Kd*filtered_difference(e)/dt).
   The derivative is low-pass filtered; no integral term. Initial Kp=9, Kd=0.4.
   Speed drops smoothly as absolute error grows; line speed defaults to 6.
   Line speed (0-150), Kp, Kd and steering limit are adjustable in the GUI.
   Line following requires separate low-speed calibration; do not assume the
   high-speed ceiling is stable for line tracking.
   If steering goes away from the chosen edge, STOP and click Flip line steering.
   Try again. To tune: start Kd=0, Kp=4-6 and low lineSpeed, then increase Kp
   until the robot corrects, reduce if oscillating, add a small amount of Kd.
   If the measured reflectance stays near one extreme for ~0.8 s, V2 disarms
   instead of blindly searching for the line. Use a broad gentle track first.
   With default c.lineGuard=true the sonar must have a valid target/echo above
   20 cm; no echo stops. This is intentionally conservative. To demonstrate
   independent line-following on a supervised open tabletop-free floor with
   no obstacle detection, disarm and uncheck Sonar guard in line mode.
   Without sonar guard, this mode has NO obstacle sensing. Supervise closely.
   Captured GUI values are session-only. Save the measured values manually
   in your c.black/c.white or in the config file to reuse them.

5. SENSOR RECOVERY AND USB FAULTS
--------------------------------
The previous V2 GUI stopped the MATLAB timer and disabled its controls after a
sensor/USB exception. The revised dark GUI separates safety from interface
availability. A fault disarms motion and sends zero references on a best-effort
basis. The brick's existing 0.8 s watchdog remains the fallback if USB writes fail.

- SENSOR RECOVERY (amber): a no-echo value (~255 cm), invalid/wrong sensor type
  or completed but slow read stops movement and automatically retries after
  about 0.6 s. Present a valid target or reconnect the correct sensor. Three
  consecutive fresh valid measurements plus a successful zero write are required
  to re-enable START. Motion never resumes automatically.
- USB / READ PAUSED (red): protocol mismatch, write failure, read exception or
  other software/timer error pauses polling. Read the error below the status or
  in the MATLAB Command Window. Use RETRY SENSOR to retry the same io transport.
  If USB itself is disconnected or the io object is broken, close the GUI,
  stop/support the robot, reconnect the working io, then restart the GUI.
  An indefinitely blocking low-level io.read() may still temporarily freeze
  MATLAB callbacks; this version does not change the RWTH USB driver.
- Controls, mode switching, Stop and Retry remain usable while disarmed after
  a fault. Only Start/interlocks and line capture require good sensor data.
  Changing modes or changing the sonar guard resets measurement readiness.
- A red Stop button requests zero movement; it is not a hardware emergency stop.
  Make sure the robot is clear of people and objects during tests, especially
  when moving backward. Physical stopping may be needed on connection loss.
- Sensor ports and the low-level RWTH read signature are unchanged. If using only
  the color sensor, set c.initialMode='line'; c.lineGuard=false; before opening
  the dashboard, or run the separate color avoidance add-on.
- The GUI displays measured update frequency and USB request/reply time. It
  requests a 0.10 s delay between iterations, not a guaranteed 10 Hz. Any
  read above c.maxReadTime or active update gap above c.maxGap stops motion.
- If repeatedly seeing an unrelated or malformed reply, close other USB
  clients, stop/support the robot and reconnect. Do not mix direct commands
  from multiple clients. The revised ev3V2Read prints actual and expected
  counters and raw initial bytes on mismatches, preserves signed byte values,
  recognizes a validated leading zero report ID, and reads up to three
  well-formed replies for one request (never sends duplicate requests).
  It rejects unrelated replies and still checks status, length and sensor ID.
  Use a stationary, supported robot to isolate the transport:
      c = ev3V2Config();
      [s,dt] = ev3V2Read(io,c,'sonar',true);
  This sends no motor/mailbox commands. If it works with the brick program
  stopped, repeat with USB_HS_Continuous running. If it still fails, collect
  the printed TX/RX details. The low-level read may block beyond the host
  time budget if the driver has no timeout. Help: methods(io), help usbBrickIO/read.

Optional no-hardware GUI recovery test (graphical MATLAB only):
    testEV3V2GuiRecovery
It uses a mock transport, checks no-echo and wrong-sensor recovery, manual retry
after a wrong reply, and verifies that the Start button is re-enabled without
automatically arming. This test has not been executed in the author environment.

6. FILES / VALIDATION
----------------------
EV3_HighSpeed_Continuous.ev3: common V1 HS / V2 HS project with new high-speed tab.
ev3V1Limits.m: shared host envelope; do not exceed matching brick ceiling.
EV3V1Controller.m and helpers: manual control with +/-150 command limit.
EV3V2Controller.m: autonomous GUI, live adjustments, sensor feedback, arm/stop and calibration.
ev3V2Config.m: ports, timing, gains and limits.
ev3V2Read.m: MATLAB USB sensor request/reply.
ev3V2SensorPacket.m / ev3V2Decode.m: packet construction / validated parsing.
ev3V2Step.m: signed distance control and other high-level control algorithms.
EV3V2ColorAvoidance.m: separate color-only avoidance add-on; close GUI first.
  Read-only test: EV3V2ColorAvoidance(io,0). Red avoidance: EV3V2ColorAvoidance(io,5,-5).
testEV3V2Sensors.m: stationary hardware diagnostic.
testEV3V2Offline.m / EV3V2MockIO.m: offline test and fake transport.
testEV3V2GuiRecovery.m: optional no-hardware GUI fault/retry test.
README_V1.txt: high-speed V1 guide and incremental acceptance tests.

LEGO documentation: EV3 Communication Developer Kit section 4.2.3, and
EV3 Firmware Developer Kit section 4.8 and section 5 (color 29, sonar 30).
The sensor queries use standard direct commands, not transmission-ratio motor
movement conversion. Packet layout was checked against official documentation.
No MATLAB execution, RWTH physical USB interface, or EV3 firmware runtime was
available for testing in the creation environment. The included V2 software
therefore requires the stepwise hardware acceptance above. The original V1 program and all custom My Blocks are retained byte-for-byte;
the new program differs only by its two speed-limit values. This is reactive navigation, not SLAM, path mapping or autonomous
self-righting; those need separate hardware/software validation. V3 is not
included. No firmware changes are intended.
