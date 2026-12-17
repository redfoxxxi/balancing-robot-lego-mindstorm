function EV3V2ColorAvoidance(io,target,reverseRef)
% Color-only V2 add-on. Keep USB_V1_Continuous running on the EV3.
% Requires the original EV3_V2 MATLAB helpers on the path.
% EV3V2ColorAvoidance(io,0)     : read colors for 20 s; no movement.
% EV3V2ColorAvoidance(io,5,-5)  : red -> one short backward movement.
% Set reverseRef to +5 only if the physical drive direction is reversed.
% Close the V1/V2 GUI first. Use a single USB connection.
if nargin < 2, target=5; end
if nargin < 3, reverseRef=-5; end
validateattributes(target,{'numeric'},{'real','finite','scalar','integer','>=',0,'<=',7});
validateattributes(reverseRef,{'numeric'},{'real','finite','scalar','>=',-10,'<=',10});
assert(target==0 || reverseRef~=0,'Set a nonzero reverse reference.');
c=ev3V2Config();  % colorPort defaults to 3; do not address gyro on port 2
names={'No color','Black','Blue','Green','Yellow','Red','White','Brown'};
persistent counter
if isempty(counter), counter=50000; end
cleanup=onCleanup(@()balanceBestEffort(io,c.includeNull)); %#ok<NASGU>
ev3V1Send(io,0,0,c.includeNull);
hits=0;
if target==0
    fprintf('Color test only: no movement.\n');
else
    fprintf('Waiting for %s (ID %d). One avoidance movement, then stop.\n',names{target+1},target);
end
t=tic;
while toc(t)<20
    counter=50000+mod(counter-50000+1,15000);
    [packet,~]=ev3V2SensorPacket(c.colorPort,29,counter);
    % Existing one-sensor packet: READY_SI mode operand at byte 19.
    assert(numel(packet)==21 && packet(14)==153 && packet(15)==29 && packet(19)==0, ...
        'Unexpected V2 sensor packet layout.');
    packet(19)=uint8(2);  % native EV3 color ID mode, rather than reflection
    readTimer=tic;
    io.write(packet);
    reply=io.read();
    assert(toc(readTimer)<=c.maxReadTime,'Sensor response too slow.');
    color=ev3V2Decode(reply,counter,29);
    assert(isfinite(color) && color>=0 && color<=7 && color==fix(color), ...
        'Invalid EV3 color ID.');
    fprintf('Detected color %d: %s\n',color,names{color+1});
    if target>0 && color==target
        hits=hits+1;
    else
        hits=0;
    end
    if hits>=2 && toc(t)<20
        fprintf('Target detected. Backward reference %.1f for 0.6 seconds.\n',reverseRef);
        ev3V1DriveFor(io,reverseRef,0,0.6,c.includeNull);
        fprintf('Movement complete. Returning to stationary balance.\n');
        return
    end
    pause(0.1);
end
fprintf('Color test finished without further movement.\n');
end

function balanceBestEffort(io,includeNull)
try
    ev3V1Send(io,0,0,includeNull);
catch ME
    warning('ColorAvoidance:StopWrite','Zero reference write failed: %s. Stop on brick if necessary.',ME.message);
end
end
