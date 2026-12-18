function fig = EV3V1Controller(io, includeNull)
% EV3V1Controller(io) - USB-only Version 1 manual driving panel.
% EV3V1Controller()   - simulation/preview (no hardware connection).
% Start USB_HS_Continuous manually, let the robot balance, then Enable.
% Mouse directions latch for the selected run limit; keyboard is hold-to-drive.
% Timer 6 and 7 on the brick must be tested before using continuous motion.
if nargin<1, io=[]; end
if nargin<2, includeNull=true; end
validateattributes(includeNull,{'numeric','logical'},{'scalar','binary'});
limits=ev3V1Limits();
sim=isempty(io);
if ~sim && ~ismethod(io,'write'), error('Pass the working usbBrickIO object.'); end
if ~isempty(findall(0,'Type','figure','Tag','EV3V1Panel'))
    error('Close the existing V1 panel before opening a second one.');
end
bg=[0.08 0.12 0.18]; card=[0.12 0.17 0.24]; fg=[0.94 0.96 1]; muted=[0.65 0.73 0.83]; accent=[0.16 0.48 0.72];
fig=figure('Name','EV3 | V1 Experimental high-speed controller','NumberTitle','off', ...
    'MenuBar','none','ToolBar','none','Color',bg,'Position',[100 100 840 620], ...
    'Resize','off','Tag','EV3V1Panel','WindowKeyPressFcn',@keyDown, ...
    'WindowKeyReleaseFcn',@keyUp,'CloseRequestFcn',@closePanel);
armed=false; busy=false; closing=false; fault=false; direction=[0 0];
keys=false(1,4); blockedKeys=false(1,4); keyMode=false; motionClock=[]; activeLimit=10; lastTx=[]; sent=[0 0]; packets=0; mode='DISARMED';
tm=[];leftPanel=[];rightPanel=[];bottomPanel=[];
label([25 572 790 32],'EV3  /  MANUAL DRIVE     V1 HS',22,fg,bg,'left');
if sim, subtitle='SIMULATION PREVIEW  |  No hardware writes'; else, subtitle='EXPERIMENTAL +/-150  |  Start at low speed'; end
label([28 541 780 24],subtitle,11,muted,bg,'left');
% Left card: directional commands.
leftPanel=uipanel(fig,'Units','pixels','Position',[22 155 425 370],'BackgroundColor',card,'BorderType','none');
label([40 488 390 25],'DIRECTION CONTROL',12,fg,card,'left');
label([40 460 390 22],'Click a direction, or hold WASD / arrow keys.',10,muted,card,'left');
% Button grid: speed sign, steering sign. Direction signs match prior tests.
button([52 388 112 56],'FORWARD LEFT',@(~,~)selectDir([1 -1]),accent);
button([175 388 112 56],'FORWARD',@(~,~)selectDir([1 0]),accent);
button([298 388 112 56],'FORWARD RIGHT',@(~,~)selectDir([1 1]),accent);
button([52 320 112 56],'TURN LEFT',@(~,~)selectDir([0 -1]),accent);
button([175 320 112 56],'STOP / BALANCE',@(~,~)stopMotion(),[0.66 0.18 0.19]);
button([298 320 112 56],'TURN RIGHT',@(~,~)selectDir([0 1]),accent);
button([52 252 112 56],'BACK LEFT',@(~,~)selectDir([-1 -1]),accent);
button([175 252 112 56],'BACKWARD',@(~,~)selectDir([-1 0]),accent);
button([298 252 112 56],'BACK RIGHT',@(~,~)selectDir([-1 1]),accent);
label([40 205 390 28],'ESC = stop and keep balancing',11,fg,card,'left');
label([40 172 390 28],'Click again to renew a continuous run.',10,muted,card,'left');
% Right card: limits, status.
rightPanel=uipanel(fig,'Units','pixels','Position',[463 155 355 370],'BackgroundColor',card,'BorderType','none');
label([482 488 315 25],'MOVEMENT SETTINGS',12,fg,card,'left');
speedLabel=label([482 451 315 24],sprintf('Speed reference: %d  /  %d',limits.defaultSpeed,limits.maxSpeed),11,fg,card,'left');
speedSlider=uicontrol(rightPanel,'Style','slider','Units','pixels','Position',[19 268 315 23], ...
    'Min',0,'Max',limits.maxSpeed,'Value',limits.defaultSpeed,'SliderStep',[1/limits.maxSpeed 5/limits.maxSpeed],'Callback',@refreshSettings);
steerLabel=label([482 387 315 24],'Steering reference: 10  /  30',11,fg,card,'left');
steerSlider=uicontrol(rightPanel,'Style','slider','Units','pixels','Position',[19 204 315 23], ...
    'Min',0,'Max',limits.maxSteer,'Value',10,'SliderStep',[1/limits.maxSteer 5/limits.maxSteer],'Callback',@refreshSettings);
label([482 319 315 25],'Maximum run per action (seconds)',11,fg,card,'left');
durationEdit=uicontrol(rightPanel,'Style','edit','Units','pixels','Position',[19 132 85 29],'String','10', ...
    'BackgroundColor',bg,'ForegroundColor',fg,'FontSize',11,'Callback',@checkDuration);
label([578 287 215 29],'1-30 s; default 10 s',10,muted,card,'left');
armButton=button([482 235 315 40],'ENABLE CONTROL',@toggleArm,[0.12 0.43 0.33]);
stateText=label([482 190 315 34],'DISARMED',13,fg,card,'left');
% Bottom status strip.
bottomPanel=uipanel(fig,'Units','pixels','Position',[22 20 796 118],'BackgroundColor',card,'BorderType','none');
commandText=label([40 95 760 28],'Requested: speed 0   |   steering 0',13,fg,card,'left');
txText=label([40 65 760 24],'No transmission yet.',11,muted,card,'left');
messageText=label([40 34 760 24],'Start the brick program and establish balance before enabling.',10,muted,card,'left');
tm=timer('ExecutionMode','fixedSpacing','Period',0.20,'BusyMode','drop', ...
    'Name','EV3V1Heartbeat','TimerFcn',@tick,'ErrorFcn',@timerError);
start(tm);

    function [parent,pos]=panelParent(pos)
        parent=fig;
        if pos(2)>=155 && pos(2)<525
            if pos(1)<450 && ~isempty(leftPanel),parent=leftPanel;pos(1:2)=pos(1:2)-[22 155];
            elseif pos(1)>=463 && ~isempty(rightPanel),parent=rightPanel;pos(1:2)=pos(1:2)-[463 155];end
        elseif pos(2)>=20 && pos(2)<138 && ~isempty(bottomPanel)
            parent=bottomPanel;pos(1:2)=pos(1:2)-[22 20];
        end
    end
    function h=label(pos,txt,fs,col,back,align)
        [parent,pos]=panelParent(pos);
        h=uicontrol(parent,'Style','text','Units','pixels','Position',pos,'String',txt, ...
            'FontSize',fs,'ForegroundColor',col,'BackgroundColor',back,'HorizontalAlignment',align);
    end
    function h=button(pos,txt,cb,col)
        [parent,pos]=panelParent(pos);
        h=uicontrol(parent,'Style','pushbutton','Units','pixels','Position',pos,'String',txt, ...
            'FontSize',10,'FontWeight','bold','ForegroundColor',[1 1 1],'BackgroundColor',col,'Callback',cb);
    end
    function refreshSettings(~,~)
        if closing,return,end
        set(speedLabel,'String',sprintf('Speed reference: %d  /  %d',round(get(speedSlider,'Value')),limits.maxSpeed));
        set(steerLabel,'String',sprintf('Steering reference: %d  /  30',round(get(steerSlider,'Value'))));
    end
    function d=runLimit()
        d=str2double(get(durationEdit,'String'));
        if ~isfinite(d),d=10;end
        d=max(1,min(30,d));
        set(durationEdit,'String',num2str(d));
    end
    function checkDuration(~,~),runLimit();end
    function toggleArm(~,~)
        if closing || fault,return,end
        if armed
            armed=false;stopMotion();mode='DISARMED';
            set(armButton,'String','ENABLE CONTROL','BackgroundColor',[0.12 0.43 0.33]);
            set(messageText,'String','Disarmed; zero reference will be refreshed.');
        else
            armed=true;stopMotion();mode='ARMED / BALANCE';
            set(armButton,'String','DISARM CONTROL','BackgroundColor',[0.46 0.31 0.15]);
            set(messageText,'String','Enabled. Choose a direction; STOP returns to balancing.');
        end
        updateState();
    end
    function selectDir(d)
        if closing || fault || ~armed,return,end
        blockedKeys=blockedKeys|keys;keys(:)=false;keyMode=false;direction=d;activeLimit=runLimit();motionClock=tic;mode='DRIVING';updateState();
    end
    function stopMotion()
        direction=[0 0];blockedKeys=blockedKeys|keys;keys(:)=false;keyMode=false;motionClock=[];
        if armed,mode='ARMED / BALANCE';else,mode='DISARMED';end
        if ~closing,updateState();end
    end
    function idx=keyIndex(k)
        switch lower(k)
            case {'uparrow','w'},idx=1;
            case {'downarrow','s'},idx=2;
            case {'leftarrow','a'},idx=3;
            case {'rightarrow','d'},idx=4;
            otherwise,idx=0;
        end
    end
    function keyDown(~,e)
        if closing || fault,return,end
        if strcmp(e.Key,'escape'),stopMotion();return,end
        % Do not intercept text editing of the duration field.
        if isequal(get(fig,'CurrentObject'),durationEdit),return,end
        i=keyIndex(e.Key);if i==0 || ~armed,return,end
        if blockedKeys(i),return,end
        if ~keyMode
            keys(:)=false;keyMode=true;activeLimit=runLimit();motionClock=tic;
        elseif ~any(keys)
            activeLimit=runLimit();motionClock=tic;
        end
        keys(i)=true;direction=[double(keys(1))-double(keys(2)),double(keys(4))-double(keys(3))];
        mode='DRIVING / KEYBOARD';updateState();
    end
    function keyUp(~,e)
        if closing,return,end
        i=keyIndex(e.Key);if i==0,return,end
        blockedKeys(i)=false;
        if ~keyMode,return,end
        keys(i)=false;direction=[double(keys(1))-double(keys(2)),double(keys(4))-double(keys(3))];
        if ~any(keys),stopMotion();else,updateState();end
    end
    function cmd=requested()
        if armed && ~fault
            cmd=[direction(1)*round(get(speedSlider,'Value')),direction(2)*round(get(steerSlider,'Value'))];
        else,cmd=[0 0];end
    end
    function updateState()
        if closing || ~isgraphics(fig),return,end
        cmd=requested();
        set(stateText,'String',mode);
        set(commandText,'String',sprintf('Requested: speed %+d   |   steering %+d',cmd(1),cmd(2)));
    end
    function tick(~,~)
        if closing || busy || fault || ~isgraphics(fig),return,end
        busy=true;
        guard=onCleanup(@unlock); %#ok<NASGU>
        % A delayed host heartbeat disarms instead of silently resuming motion.
        if armed && ~isempty(lastTx) && toc(lastTx)>0.8
            armed=false;stopMotion();set(armButton,'String','ENABLE CONTROL');
            set(messageText,'String','Heartbeat delayed. Disarmed; re-enable only after checking robot.');
        end
        if ~isempty(motionClock) && toc(motionClock)>=activeLimit
            stopMotion();set(messageText,'String','Run limit reached; choose a direction again to renew.');
        end
        cmd=requested();
        try
            if ~sim,ev3V1Send(io,cmd(1),cmd(2),includeNull);end
            sent=cmd;packets=packets+2;lastTx=tic;
            if closing || ~isgraphics(fig),return,end
            if sim,tag='Simulated';else,tag='USB written (receipt not confirmed)';end
            set(txText,'String',sprintf('%s: %+d / %+d    |    %d packets',tag,sent(1),sent(2),packets));
            updateState();
        catch ME
            fail(ME.message);
        end
    end
    function unlock(),busy=false;end
    function fail(msg)
        fault=true;armed=false;direction=[0 0];keys(:)=false;mode='USB FAULT / DISARMED';
        if ~isempty(tm) && isvalid(tm),stop(tm);end
        if ~closing && isgraphics(fig)
            set(armButton,'Enable','off');set(txText,'String','Transmission stopped.');
            set(messageText,'String','Stop on brick. Reset USB; reopen GUI to reconnect.');updateState();
        end
        warning('EV3V1:Connection','%s',msg);
    end
    function timerError(~,~),fail('MATLAB timer failed.');end
    function closePanel(~,~)
        if closing,return,end
        closing=true;armed=false;direction=[0 0];
        if ~isempty(tm) && isvalid(tm),stop(tm);delete(tm);end
        % If a write is already in progress, avoid a second writer; watchdog is fallback.
        if ~sim && ~busy
            try,ev3V1Send(io,0,0,includeNull);catch ME,warning('EV3V1:Close','Zero write failed: %s',ME.message);end
        end
        if isgraphics(fig),delete(fig);end
    end
end
