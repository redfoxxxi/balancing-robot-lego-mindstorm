function testEV3V2GuiRecovery()
% Optional MATLAB GUI acceptance test. MOCK IO only; no physical robot.
% Requires a graphical MATLAB session. Tests recovery, retry and no auto-arm.
assert(isempty(findall(groot,'Type','figure','Tag','EV3V2Dashboard')), ...
    'Close the existing V2 dashboard before running this test.');
mock=EV3V2MockIO();
c=ev3V2Config(); c.initialMode='follow'; c.runSeconds=30;
EV3V2Controller(mock,c);
f=findall(groot,'Type','figure','Tag','EV3V2Dashboard');
assert(isscalar(f),'Mock dashboard not found.');
clean=onCleanup(@()closeIfOpen(f)); %#ok<NASGU>
startButton=findobj(f,'Tag','EV3V2Start');
stopButton=findobj(f,'Tag','EV3V2Stop');
retry=findobj(f,'Tag','EV3V2Retry');
mode=findobj(f,'Tag','EV3V2Mode');
status=findobj(f,'Tag','EV3V2Connection');
waitUntil(@()strcmp(get(startButton,'Enable'),'on'),6,'Initial sensor readiness');
feval(get(startButton,'Callback'),startButton,[]);
waitUntil(@()strcmp(get(status,'String'),'ARMED / MOVING'),3,'Arming');
mock.Distance=255; % EV3 no-echo sentinel
waitUntil(@()strcmp(get(status,'String'),'SENSOR RECOVERY'),6,'No echo disarms');
assert(strcmp(get(startButton,'Enable'),'off'));
assert(strcmp(get(mode,'Enable'),'on') && strcmp(get(retry,'Enable'),'on'));
mock.Distance=40;
waitUntil(@()strcmp(get(status,'String'),'READY / DISARMED'),8,'Automatic sensor recovery');
assert(strcmp(get(startButton,'Enable'),'on'),'Recovery must remain disarmed.');
% Wrong sensor type is a recoverable sensor fault.
mock.WrongType=true;
waitUntil(@()strcmp(get(status,'String'),'SENSOR RECOVERY'),6,'Wrong type recovery');
mock.WrongType=false;
waitUntil(@()strcmp(get(status,'String'),'READY / DISARMED'),8,'Corrected type');
% An unrelated reply pauses polling. Manual retry must not auto-arm.
mock.WrongCounter=true;
waitUntil(@()strcmp(get(status,'String'),'USB / READ PAUSED'),6,'Wrong reply pause');
assert(strcmp(get(mode,'Enable'),'on') && strcmp(get(retry,'Enable'),'on'));
mock.WrongCounter=false;
feval(get(retry,'Callback'),retry,[]);
waitUntil(@()strcmp(get(status,'String'),'READY / DISARMED'),8,'Manual retry');
assert(strcmp(get(startButton,'Enable'),'on'));
feval(get(startButton,'Callback'),startButton,[]);
waitUntil(@()strcmp(get(status,'String'),'ARMED / MOVING'),3,'Re-arming');
feval(get(stopButton,'Callback'),stopButton,[]);
waitUntil(@()strcmp(get(status,'String'),'READY / DISARMED'),3,'Explicit stop');
fprintf('V2 mock GUI recovery checks passed. No hardware was contacted.\n');
end

function waitUntil(predicate,seconds,description)
t=tic;
while toc(t)<seconds
    drawnow;
    if predicate(), return; end
    pause(0.05);
end
error('EV3:V2MockGUI','Timed out: %s',description);
end

function closeIfOpen(f)
if isgraphics(f), close(f); end
end
