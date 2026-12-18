function testEV3V2GuiRecovery()
% Optional graphical MATLAB acceptance test. MOCK IO only, no physical robot.
assert(isempty(findall(groot,'Type','figure','Tag','EV3V2Dashboard')), ...
    'Close the existing V2 dashboard before running this test.');
mock=EV3V2MockIO(); mock.Distance=255;
c=ev3V2Config(); c.initialMode='follow'; c.runSeconds=4;
c.maxSpeed=10; c.followSteer=5;
EV3V2Controller(mock,c);
f=findall(groot,'Type','figure','Tag','EV3V2Dashboard');
assert(isscalar(f),'Mock dashboard not found.');
clean=onCleanup(@()closeIfOpen(f)); %#ok<NASGU>
startButton=findobj(f,'Tag','EV3V2Start');
stopButton=findobj(f,'Tag','EV3V2Stop');
retry=findobj(f,'Tag','EV3V2Retry');
mode=findobj(f,'Tag','EV3V2Mode');
status=findobj(f,'Tag','EV3V2Connection');
% No echo before arming must not prevent Start.
waitUntil(@()strcmp(get(status,'String'),'DISARMED / WAITING'),6,'Initial no echo');
assert(strcmp(get(startButton,'Enable'),'on'));
feval(get(startButton,'Callback'),startButton,[]);
waitUntil(@()strcmp(get(status,'String'),'ARMED / WAITING'),3,'Armed without echo');
initialZeros=mock.ZeroWrites;
% Wait longer than the configured valid-data run limit.
pause(4.5); drawnow;
assert(strcmp(get(status,'String'),'ARMED / WAITING'));
assert(mock.LastSpeed==0 && mock.LastSteer==0 && mock.ZeroWrites>initialZeros);
% Valid input resumes automatically and uses actual configured references.
mock.Distance=50;
waitUntil(@()strcmp(get(status,'String'),'ARMED / ACTIVE') && ...
    mock.LastSpeed==10 && mock.LastSteer==5,3,'Automatic movement on detection');
mock.Distance=255;
waitUntil(@()strcmp(get(status,'String'),'ARMED / WAITING') && ...
    mock.LastSpeed==0 && mock.LastSteer==0,3,'Target loss zeros both references');
mock.Distance=10;
waitUntil(@()strcmp(get(status,'String'),'ARMED / ACTIVE') && ...
    mock.LastSpeed==-10,3,'Automatic resumption on close target');
% Wrong sensor type is a wait, not a protocol fault.
mock.WrongType=true;
waitUntil(@()strcmp(get(status,'String'),'ARMED / WAITING') && ...
    mock.LastSpeed==0 && mock.LastSteer==0,3,'Missing/wrong sensor waits');
mock.WrongType=false;
mock.Distance=50;
waitUntil(@()strcmp(get(status,'String'),'ARMED / ACTIVE') && ...
    mock.LastSpeed==10,3,'Correct sensor resumes');
% Explicit stop while waiting cancels automatic resumption.
mock.Distance=255;
waitUntil(@()strcmp(get(status,'String'),'ARMED / WAITING'),3,'Wait before explicit stop');
feval(get(stopButton,'Callback'),stopButton,[]);
mock.Distance=50;
waitUntil(@()strcmp(get(status,'String'),'READY / DISARMED'),3,'User stop stays disarmed');
assert(mock.LastSpeed==0 && mock.LastSteer==0);
% Unrelated replies still pause and disarm. Recovery never auto-arms.
feval(get(startButton,'Callback'),startButton,[]);
waitUntil(@()mock.LastSpeed==10,3,'Re-arm');
mock.WrongCounter=true;
waitUntil(@()strcmp(get(status,'String'),'USB / READ PAUSED'),6,'Protocol fault');
assert(mock.LastSpeed==0 && mock.LastSteer==0);
assert(strcmp(get(startButton,'Enable'),'off'));
assert(strcmp(get(mode,'Enable'),'on') && strcmp(get(retry,'Enable'),'on'));
mock.WrongCounter=false;
mock.Distance=255;
feval(get(retry,'Callback'),retry,[]);
waitUntil(@()strcmp(get(status,'String'),'DISARMED / WAITING'),6,'Manual retry with no echo');
assert(strcmp(get(startButton,'Enable'),'on') && mock.LastSpeed==0);
% Fixed obstacle mode waits without echo but a real stop threshold disarms.
set(mode,'Value',1);
feval(get(mode,'Callback'),mode,[]);
feval(get(startButton,'Callback'),startButton,[]);
waitUntil(@()strcmp(get(status,'String'),'ARMED / WAITING'),3,'Obstacle waits');
mock.Distance=50;
waitUntil(@()mock.LastSpeed==10 && mock.LastSteer==0,3,'Obstacle constant approach');
mock.Distance=20;
waitUntil(@()strcmp(get(status,'String'),'READY / DISARMED') && mock.LastSpeed==0,3,'Obstacle threshold disarms');
mock.Distance=50; pause(0.3); drawnow;
assert(mock.LastSpeed==0 && mock.LastSteer==0);
fprintf('V2 mock GUI waiting/recovery checks passed. No hardware was contacted.\n');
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
