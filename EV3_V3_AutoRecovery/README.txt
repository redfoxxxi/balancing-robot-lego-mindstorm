EV3 V3 | EXPERIMENTAL TWO-ARM FALL RECOVERY
=========================================
For the existing RWTH EV3 Toolbox, MATLAB R2020b and stock EV3-G firmware.
No firmware update or replacement is required. The V1 / V2 programs and
high-speed controller MATLAB files in this archive are retained.

IMPORTANT: V3 is a new, uncompiled EV3-G prototype. Original project source
and XML wire/terminal structure were checked; the proprietary LEGO compiler,
MATLAB and physical EV3 were not available here. Do NOT treat it as proven
self-righting or as a physical safety system. First test on a supported robot
with space around moving arms/wheels; keep fingers out of gears and the arms'
sweep. Have someone ready to stop the brick and support the robot.
The mechanism must actually reach the floor and lift the chassis without
binding. A fully horizontal robot may be beyond the available motor torque.

1 | WIRING
----------
A & D: original wheel motors, unchanged.
B: FRONT recovery arm, deploy in negative motor direction, retract positive.
C: REAR recovery arm, deploy in positive motor direction, retract negative.
Gyro input 2: original gyro and rate-based angle estimator, unchanged.
Color input 3 and ultrasonic input 4: same V2 defaults (configure if needed).
Positive estimated angle = forward fall (confirmed by user).
Negative estimated angle = backward fall.
Both arms MUST have clear and mechanically reproducible stowed positions.
The startup program zeroes the B/C encoder coordinates at these positions.
Never start the V3 program with a deployed arm.

2 | CALIBRATE FIRST
-------------------
Place robot on a stable support with wheels free and arms clear of the support.
Stop ALL programs on the EV3. Close LEGO EV3-G editor and any V1/V2 controller.
Use a single USB object in MATLAB Current Folder:
    io = usbBrickIO('debug', true);
    EV3V3Calibrate(io)

Confirm the supported/stopped checkbox. Live monitoring starts automatically
at a requested interval of 0.20 seconds (actual rate depends on USB).
The encoder panel shows raw angle, recorded stowed zero, deployment travel
and remaining travel to the entered target. The chart shows direction-
normalized deployment travel from first reading or recorded stowed zero.
Positive travel on both traces means deploying; the raw B angle decreases.
Actual type, read rate, round-trip time and reply counter are also displayed.

Front B:
  1. Jog RETRACT (+) / DEPLOY (-) as needed to the real stowed position.
  2. Press Record stowed. This records a software reference, not a hardware
     encoder reset.
  3. Jog DEPLOY (-) in small pulses until the arm reaches its support position.
  4. Watch the live travel. Press Capture travel to copy its measured
     positive magnitude to Target travel, or type the measured magnitude.
  5. Jog RETRACT (+) until raw angle equals its recorded stowed value.
Rear C:
  1. Repeat the same steps using DEPLOY (+), RETRACT (-).
  2. The target field is again a POSITIVE magnitude; the generator assigns
     B a negative sign and C a positive sign automatically.

Adjust jog power 10-25 and pulse length 60-250 ms (defaults 15 and 120 ms).
Each press sends ONE firmware-timed pulse. Wait to inspect the mechanism
before another press. Stop before any hard stop. Do not force a stuck arm.
Target values measure MOTOR-SHAFT rotation, not an arm's geometric angle.
Travel does not need to be the same for B and C. No angles have been guessed.

If the encoder panel shows --, NaN or an error:
 - Default INPUT_DEVICE reader queries type/mode and degree position of
   motor sensor ports 17 (B) and 18 (C), using the same GET_TYPEMODE and
   READY_SI approach as V2's ultrasonic and color reader.
 - The alternate OUTPUT_READ reader uses direct motor indexes 1 and 2.
   Select it and record stowed again (the two readings may have different
   absolute zero references). Retry monitor resumes after a transport error.
 - After three transport failures, polling pauses to avoid spamming USB.
   The full error and received frame/counter details appear in MATLAB.
   A correctly framed reply with an invalid motor sample shows -- for that
   motor, without inventing a value. Jogging remains one bounded pulse.
 - To isolate the USB reader, close the GUI, keep the brick program stopped:
       testEV3V3Encoders(io)
   It tries both read methods without movement.
 - Close other USB clients including the LEGO editor and reconnect if reply
   counters do not match. The low-level RWTH read may block if its driver
   has no timeout; a MATLAB timer cannot interrupt that blocking call.
 - If neither read method works, use EV3 Port View to measure the difference
   between stowed and deployed in signed motor degrees. Enter each measured
   POSITIVE magnitude manually; return BOTH arms physically to stowed.
   Check the manual measured-values confirmation. No software verification
   of stow is possible in that fallback, so verify it yourself.

Once both targets are 10..360 degrees and both arms are returned within
5 degrees of the recorded stowed values, click GENERATE CALIBRATED .EV3.
(Manual mode requires your explicit measured/stowed confirmation instead.)
The generated file EV3_V3_Calibrated.ev3 appears in the package folder.
Close calibration, release MATLAB USB and then open that file in EV3-G.
The uncalibrated EV3_V3_Template.ev3 has recovery disabled (enable=0).
There is deliberately NO guessed deployment distance.
You may also generate from independently measured signed travels:
    EV3V3Configure(B_signed_negative,C_signed_positive)
Example only: measured B=-75, C=+90:
    EV3V3Configure(-75,90)
Use your actual measured values. B range -360..-10; C range +10..+360.
The optional third settings struct changes threshold and powers:
    settings=struct('trigger',15,'deployPower',30,'retractPower',18,'timeout',4);
    EV3V3Configure(B_signed_negative,C_signed_positive,settings)
The constraints remain trigger 8..35 degrees, deploy power 10..45, retract
power 10..30, timeout 2..6 seconds. These are engineering test limits,
not a proven tuning for the robot.

3 | DOWNLOAD AND TEST
---------------------
Open EV3_V3_Calibrated.ev3 in the same LEGO EV3-G editor used for V2.
Two new program tabs:
  USB_V3_Single: B only for positive angle, C only for negative angle.
  USB_V3_Both: deploy both calibrated arms on a fall.
Download the selected tab, then manually run it on the EV3 while upright and
stationary with both arms STOWED. The existing Initialize block calibrates
the gyro, and V3Setup resets arm encoder coordinates to zero.

Test single-arm recovery FIRST:
 A. Keep the robot supported. Confirm idle balance with the arms retracted.
 B. Gently incline forward beyond the trigger (default 15 degrees) without
    letting the robot drop. Verify ONLY B deploys, wheels brake, C stays home.
 C. Guide the robot near upright to test re-engagement and arm retraction.
 D. Repeat rearward; verify C deploys.
 E. Only when both individual directions are mechanically correct, test the
    dual-arm program. Ensure both arms can deploy at once without blocking
    one another or lifting the chassis into an unstable position.
 F. Test with small supported disturbances, then on a clear floor with
    supervision. Do not begin with high-speed driving or an intentional full fall.

If the arm moves in the wrong direction, stop the brick immediately, repeat
the calibration, regenerate the project and download again. If timeout
occurs, keep the robot supported, check linkage/torque, and adjust within
limits. Do not simply increase power to force a blocked arm.

4 | ON-BRICK CONTROL STATES
---------------------------
 NORMAL (0): original PID and A/D wheel output. ReadGyro is called every loop.
     If calibrated enable is set and abs(angle) > threshold, take recovery
     branch BEFORE the normal wheel PID/error routine.
 DEPLOY (1): lock USB movement, command Move(0,0), brake A/D; select B/C
     according to angle sign (or both in dual-arm mode). Read each arm encoder,
     drive its target with bounded proportional power, brake within 5 degrees.
     Continue gyro reads. After both selected target positions are reached
     and abs(angle)<4 deg and abs(angular velocity)<12 deg/s continuously
     for roughly 0.25 s, proceed to handoff. If this condition cannot be met
     before timeout, stop all motors and exit with V3 RECOVERY FAILED.
 HANDOFF: reset wheel position reference to current measured position,
     clear old PID accumulators/previous error and error counter, preserve
     current gyro estimate (do NOT recalibrate a moving gyro), zero steering.
 HOLD (2): restart original wheel balancing, keep the recovery target positions
     for 0.4 s, with USB motion still locked.
 RETRACT (3): return both B and C to their measured zero positions at the lower
     retraction power while continuing wheel balancing. Once both reach home,
     brake arms and return to NORMAL. Timeout or recurrent excessive tilt
     during hold/retraction stops the entire program. This prevents endless
     fall-recovery cycling during an unsuccessful handoff.
 Original Errors block remains a last-resort fail-safe in normal balancing
 and during handoff/retract (e.g. power saturation unrelated to the tilt
 trigger). The original PID gains and motor wiring are unchanged.
 Timed checks depend on the EV3 program continuing to run. The altered loop
 has more work; actual loop rate and gyro estimate during rapid falls must
 be validated. No guarantee that the arms can move faster than a falling body.

5 | MATLAB MANUAL/AUTONOMOUS CONTROL AFTER TEST
-----------------------------------------------
The V3 tab retains the V1 speed/steering mailboxes, original independent
0.8 s motion watchdog, and +/-150 speed and +/-30 steering reference limits.
Close the LEGO editor after download/run. Once V3 balances:
    io = usbBrickIO('debug', true);
    EV3V1Controller(io);  % manual control
OR (do not run both)
    EV3V2Controller(io);  % V2 autonomous GUI with waiting-for-sensor behaviour
During recovery the brick suppresses MATLAB motion references. The existing
GUI continues to show requested commands, not V3 state feedback. After
successful recovery, a zero speed AND zero steering reference is required
before the V3 gate accepts movement again. Press STOP / BALANCE in the GUI
and wait for zero before re-arming; do not assume recovery means it is safe
to resume movement automatically. The robot's V2 run limit is unchanged.

6 | FILES & CHECKS
------------------
EV3_V3_Template.ev3           uncalibrated project containing original tabs
                              plus two new V3 programs and recovery My Blocks
EV3V3Calibrate.m              live encoder calibration, targets, chart and jog controls
ev3V3ArmIO.m                  dual encoder readers, bounded jog and stop commands
testEV3V3Encoders.m           read-only hardware diagnostic for both methods
EV3V3Configure.m              creates calibrated .ev3 from measured travels
testEV3V3Offline.m            mock USB + project-generation tests (no robot)
README_V1.txt / README_V2.txt  previous established V1/V2 instructions
Other .m files                unchanged V2 high-speed version 3 host software

Optional offline check in MATLAB (no io argument, no robot):
    testEV3V3Offline
    testEV3V2Offline
This tests only MATLAB-side packet assembly and project config generation,
not compilation or execution on the EV3. It uses synthetic calibration values
and saves only in a temporary directory. Do not flash the test project.

References: existing user-confirmed V2 HighSpeed project, LEGO MINDSTORMS
EV3 Firmware Developer Kit (INPUT_DEVICE READY_SI, OUTPUT_READ, OUTPUT_TIME_POWER, OUTPUT_STOP),
https://assets.education.lego.com/v3/assets/blt293eea581807678a/blt469be1e11ad37696/5f880384f71916144453a49f/lego-mindstorms-ev3-firmware-developer-kit.pdf

EV3 motor input usage example: https://ev3-dc.readthedocs.io/en/latest/examples_ev3.html
