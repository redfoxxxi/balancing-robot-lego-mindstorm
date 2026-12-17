function c = ev3V2Config()
% Hardware: do NOT change gyro port 2 or the V1 motor wiring.
c.sonarPort = 4;
c.colorPort = 3;
c.includeNull = true; % same working mailbox convention as V1
c.period = 0.10;      % requested delay between host updates, not guaranteed Hz
c.maxReadTime = 0.35;
c.maxGap = 0.55;      % disarm before V1's 0.8 s watchdog
c.runSeconds = 30;     % valid-data run time; pauses while waiting, max 120 s
c.stopCm = 20;
c.initialMode = 'follow'; % fixed reaction; use 'follow-proportional' for old law
c.targetCm = 35;
c.maxSpeed = 10;      % fixed reaction magnitude or proportional cap (0..150)
c.followKp = 0.4;     % reference units per cm; GUI range 0..15
c.followMinSpeed = 0; % optional minimum nonzero reference OUTSIDE deadband
c.followSteer = 0;    % manual steering trim; never estimates target bearing
c.distanceDeadband = 3;
c.lineSpeed = 6;
c.lineKp = 9;
c.lineKd = 0.4;
c.maxSteer = 10;
c.lineSign = 1;      % flip if it turns away from the selected line edge
c.black = NaN;       % measure on your own track before arming
c.white = NaN;
c.lineGuard = true;  % ultrasonic stop in line mode
c.lineLostSeconds = 0.8;
end
