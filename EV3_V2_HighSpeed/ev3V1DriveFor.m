function ev3V1DriveFor(io,speed,steering,seconds,includeNull)
% Continuous reference for a bounded time, then best-effort zero reference.
% Run USB_HS_Continuous, NOT USB_Combined_Test. Do not run GUI concurrently.
if nargin < 5, includeNull=true; end
validateattributes(seconds,{'numeric'},{'real','finite','scalar','>=',0,'<=',30});
limits=ev3V1Limits();
validateattributes(speed,{'numeric'},{'real','finite','scalar','>=',-limits.maxSpeed,'<=',limits.maxSpeed});
validateattributes(steering,{'numeric'},{'real','finite','scalar','>=',-limits.maxSteer,'<=',limits.maxSteer});
cleanup=onCleanup(@()balanceBestEffort(io,includeNull)); %#ok<NASGU>
t=tic;
while toc(t)<seconds
    tick=tic;
    ev3V1Send(io,speed,steering,includeNull);
    pause(max(0,min(0.25-toc(tick),seconds-toc(t))));
end
end
function balanceBestEffort(io,includeNull)
try
    ev3V1Send(io,0,0,includeNull);
catch ME
    warning('EV3V1:StopWrite','Zero reference write failed: %s. Stop on brick; verify watchdog.',ME.message);
end
end
