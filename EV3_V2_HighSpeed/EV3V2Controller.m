function EV3V2Controller(io,c)
% V2 dark dashboard. Start USB_HS_Continuous on brick first.
% One exclusive USB client. Close the V1 GUI before starting.
if nargin<1 || isempty(io), error('Pass the working USB object: EV3V2Controller(io)'); end
defaults=ev3V2Config();
limits=ev3V1Limits();
if nargin<2 || isempty(c), c=defaults; else
    fn=fieldnames(defaults);
    for j=1:numel(fn)
        if ~isfield(c,fn{j}), c.(fn{j})=defaults.(fn{j}); end
    end
end
assert(c.period>=0.05 && c.maxReadTime>0 && c.maxReadTime<c.maxGap && c.maxGap<0.8,'Invalid V2 timing.');
assert(any(c.lineSign==[-1 1]),'lineSign must be +1 or -1.');

clock=tic; active=false; closing=false;
state=[]; runUsed=0; runCounting=false; lastUpdate=NaN; lastColorRead=NaN; lastSend=NaN;
rwin=[]; modeNames={'obstacle','follow','follow-proportional','line','obstacle-proportional'};
initialMode=find(strcmp(modeNames,char(c.initialMode)),1);
if isempty(initialMode), initialMode=2; end
% Missing measurements are a wait state, NOT a transport fault.
% Hard communication/timing faults still disarm; never auto-arm after those.
sensorReady=false; fault=false; paused=false; retryAt=0; lastFault='';
retryDelay=0.6;
% MATLAB classic figure colors (compatible with R2020b).
bg=[0.065 0.083 0.115]; surface=[0.115 0.145 0.19];
inputBg=[0.17 0.215 0.28]; fg=[0.93 0.95 0.98];
muted=[0.68 0.75 0.83]; cyan=[0.34 0.83 0.92];
green=[0.35 0.88 0.66]; amber=[1.0 0.77 0.38]; red=[1.0 0.46 0.48];
controls=struct();
f=figure('Name','EV3 V2 | Experimental high-speed autonomous control','NumberTitle','off', ...
    'MenuBar','none','ToolBar','none','Color',bg,'Position',[45 35 960 680], ...
    'Resize','off','Tag','EV3V2Dashboard','CloseRequestFcn',@closeGui,'WindowKeyPressFcn',@key);
h=label([20 638 600 30],'EV3 V2 HS  |  Experimental control',20); set(h,'FontWeight','bold');
connectionLabel=label([650 638 290 30],'WAITING FOR SENSOR',12);
set(connectionLabel,'HorizontalAlignment','right','ForegroundColor',amber,'FontWeight','bold','Tag','EV3V2Connection');
label([20 599 105 27],'Operating mode',11);
modeBox=uicontrol(f,'Style','popupmenu','String',{'Obstacle stop - fixed speed','Object following - fixed speed','Object following - proportional','Line following','Obstacle stop - proportional'}, ...
    'Value',initialMode,'Position',[143 600 797 29],'FontSize',11,'Callback',@changeMode, ...
    'BackgroundColor',inputBg,'ForegroundColor',fg,'Tag','EV3V2Mode');
distanceLabel=label([20 547 450 40],'Distance: -- cm',17);
reflectionLabel=label([490 547 450 40],'Distance error: -- cm',17);
set([distanceLabel reflectionLabel],'BackgroundColor',surface,'ForegroundColor',cyan,'FontWeight','bold');
h=label([20 510 450 27],'DISTANCE & FOLLOWING',11); set(h,'ForegroundColor',muted,'FontWeight','bold');
h=label([490 510 450 27],'MOTION & STEERING',11); set(h,'ForegroundColor',muted,'FontWeight','bold');
% Controls remain available during recovery and while armed.
addSetting('targetCm','Target distance (cm)',5,200,1,20,478,{'follow','follow-proportional'});
addSetting('followKp','Distance gain (Kp)',0,15,0.1,20,441,{'follow-proportional','obstacle-proportional'});
addSetting('distanceDeadband','Deadband (cm)',0,15,0.5,20,404,{'follow','follow-proportional'});
addSetting('followMinSpeed','Min. moving speed',0,limits.maxSpeed,1,20,367,{'follow-proportional'});
addSetting('followSteer','Manual steering trim',-30,30,1,20,330,{'follow','follow-proportional'});
addSetting('stopCm','Obstacle stop (cm)',10,150,1,20,293,{'obstacle','obstacle-proportional','line'});
addSetting('maxSpeed','Speed limit',0,limits.maxSpeed,1,490,478,modeNames);
addSetting('maxSteer','Steering limit',0,30,1,490,441,{'follow','follow-proportional','line'});
addSetting('runSeconds','Valid run time (s)',1,120,1,490,404,modeNames);
addSetting('lineSpeed','Line speed',0,limits.maxSpeed,1,490,367,{'line'});
addSetting('lineKp','Line gain Kp',0,30,0.5,490,330,{'line'});
addSetting('lineKd','Line gain Kd',0,5,0.1,490,293,{'line'});

h=label([20 254 920 25],'LINE CALIBRATION  |  Disarmed only',10); set(h,'ForegroundColor',muted,'FontWeight','bold');
blackButton=button([20 219 152 30],'Capture black',@captureBlack);
whiteButton=button([182 219 152 30],'Capture white',@captureWhite);
dirButton=button([344 219 152 30],'Flip line steering',@flipLine);
guardBox=uicontrol(f,'Style','checkbox','String','Sonar guard in line mode', ...
    'Value',logical(c.lineGuard),'Position',[516 219 420 30], ...
    'BackgroundColor',bg,'ForegroundColor',fg,'Callback',@changeGuard,'FontSize',10);
calLabel=label([20 190 920 24],calText(),11); set(calLabel,'ForegroundColor',muted);
startButton=button([20 137 335 43],'START AUTONOMOUS',@startRun);
stopButton=button([367 137 335 43],'STOP / BALANCE (Esc)',@stopRun);
retryButton=button([714 137 226 43],'RETRY SENSOR',@retrySensor);
set(startButton,'BackgroundColor',[0.13 0.37 0.28],'FontWeight','bold','Tag','EV3V2Start');
set(stopButton,'BackgroundColor',[0.48 0.15 0.20],'FontWeight','bold','Tag','EV3V2Stop');
set(retryButton,'BackgroundColor',[0.40 0.29 0.12],'FontWeight','bold','Tag','EV3V2Retry');
statusLabel=label([20 100 920 30],'Disarmed - reading sensors',12);
set(statusLabel,'BackgroundColor',surface,'ForegroundColor',amber,'FontWeight','bold');
faultLabel=label([20 65 920 32],'',10); set(faultLabel,'ForegroundColor',amber);
commandLabel=label([20 37 920 25],'Speed ref: 0   |   Steer ref: 0',11);
rateLabel=label([20 10 920 22],'Update: -- Hz    USB request/reply: -- ms',10);
set(rateLabel,'ForegroundColor',muted);
tm=timer('ExecutionMode','fixedSpacing','Period',c.period,'TimerFcn',@tick, ...
    'ErrorFcn',@timerFault,'BusyMode','drop');
refreshControls();
[ok,msg]=sendZero();
if ~ok, enterFault(['USB zero write failed: ' msg],true,false); end
try
    start(tm);
catch ME
    enterFault(['Timer start failed: ' ME.message],true,true);
end

    function h=label(pos,str,fs)
        h=uicontrol(f,'Style','text','Position',pos,'String',str,'FontSize',fs,...
            'HorizontalAlignment','left','BackgroundColor',bg,'ForegroundColor',fg);
    end
    function h=button(pos,str,cb)
        h=uicontrol(f,'Style','pushbutton','Position',pos,'String',str,'FontSize',11,...
            'Callback',cb,'BackgroundColor',inputBg,'ForegroundColor',fg);
    end
    function addSetting(field,title,lo,hi,step,x,y,modes)
        validateattributes(c.(field),{'numeric'}, ...
            {'real','finite','scalar','>=',lo,'<=',hi});
        hLabel=label([x y 164 25],title,10);
        h=uicontrol(f,'Style','slider','Min',lo,'Max',hi,'Value',c.(field), ...
            'SliderStep',[step/(hi-lo) min(1,5*step/(hi-lo))], ...
            'Position',[x+168 y+5 205 19],'BackgroundColor',inputBg, ...
            'Callback',@(src,~)adjust(field,src,true));
        e=uicontrol(f,'Style','edit','String',sprintf('%.3g',c.(field)), ...
            'Position',[x+381 y+1 69 26],'FontSize',11, ...
            'BackgroundColor',inputBg,'ForegroundColor',fg, ...
            'Callback',@(src,~)adjust(field,src,false));
        controls.(field)=struct('slider',h,'edit',e,'label',hLabel,'lo',lo,'hi',hi,'step',step,'modes',{modes});
    end
    function adjust(field,src,isSlider)
        if closing, return; end
        a=controls.(field);
        if isSlider, value=get(src,'Value'); else, value=str2double(get(src,'String')); end
        if ~isfinite(value) || ~isreal(value), value=c.(field); end
        value=max(a.lo,min(a.hi,value));
        value=max(a.lo,min(a.hi,round((value-a.lo)/a.step)*a.step+a.lo));
        c.(field)=value;
        set(a.slider,'Value',value);
        set(a.edit,'String',sprintf('%.3g',value));
        if strcmp(field,'lineKp') || strcmp(field,'lineKd'), state=[]; end
    end
    function tf=canArm()
        % A healthy transport may be armed before a sensor sees a target.
        tf=~active && ~fault && ~paused;
    end
    function refreshControls()
        if closing || ~isgraphics(f), return; end
        m=selectedMode();
        fields=fieldnames(controls);
        for ii=1:numel(fields)
            a=controls.(fields{ii});
            enabled=any(strcmp(m,a.modes));
            set([a.slider a.edit],'Enable',onOff(enabled));
            if enabled, set(a.label,'ForegroundColor',fg); else, set(a.label,'ForegroundColor',muted); end
        end
        if strcmp(m,'follow')
            set(controls.maxSpeed.label,'String','Reaction speed');
            set(controls.followSteer.label,'String','Reaction steering');
        elseif strcmp(m,'obstacle')
            set(controls.maxSpeed.label,'String','Approach speed');
            set(controls.followSteer.label,'String','Manual steering trim');
        else
            set(controls.maxSpeed.label,'String','Speed limit');
            set(controls.followSteer.label,'String','Manual steering trim');
        end
        lineSelected=~active && strcmp(m,'line');
        % Guard and mode selection stay available even when sonar is faulty.
        set([dirButton guardBox],'Enable',onOff(lineSelected));
        set([blackButton whiteButton],'Enable',onOff(lineSelected && ~fault && numel(rwin)>=5 && ...
            isfinite(lastColorRead) && toc(clock)-lastColorRead<=c.maxGap));
        set(startButton,'Enable',onOff(canArm()));
        set(modeBox,'Enable',onOff(~active));
        set(retryButton,'Enable',onOff(~active));
        if active && sensorReady
            set(connectionLabel,'String','ARMED / ACTIVE','ForegroundColor',green);
        elseif active
            set(connectionLabel,'String','ARMED / WAITING','ForegroundColor',amber);
        elseif paused
            set(connectionLabel,'String','USB / READ PAUSED','ForegroundColor',red);
        elseif fault
            set(connectionLabel,'String','TIMING RECOVERY','ForegroundColor',amber);
        elseif sensorReady
            set(connectionLabel,'String','READY / DISARMED','ForegroundColor',green);
        else
            set(connectionLabel,'String','DISARMED / WAITING','ForegroundColor',amber);
        end
    end
    function s=onOff(tf)
        if tf, s='on'; else, s='off'; end
    end
    function flipLine(~,~)
        if active, return; end
        c.lineSign=-c.lineSign;
        set(calLabel,'String',calText());
    end
    function changeGuard(~,~)
        if active, set(guardBox,'Value',logical(c.lineGuard)); return; end
        c.lineGuard=logical(get(guardBox,'Value'));
        restartAcquisition('Line sensor selection changed');
    end
    function str=calText()
        str=sprintf('Black %.1f %%    White %.1f %%    Steering direction %+d',c.black,c.white,c.lineSign);
    end
    function m=selectedMode()
        m=modeNames{get(modeBox,'Value')};
    end
    function setStatus(str,tone)
        if ~isgraphics(f), return; end
        if nargin<2, tone=fg; end
        set(statusLabel,'String',str,'ForegroundColor',tone);
    end
    function changeMode(~,~)
        restartAcquisition('Mode changed');
    end
    function retrySensor(~,~)
        if ~active, restartAcquisition('Manual sensor retry'); end
    end
    function restartAcquisition(reason)
        % Clear stale measurements, but never automatically resume a run.
        active=false; state=[]; lastSend=NaN; runCounting=false;
        fault=false; paused=false; sensorReady=false; retryAt=0;
        lastColorRead=NaN; lastUpdate=NaN; rwin=[]; lastFault='';
        set(faultLabel,'String','');
        [ok,msg]=sendZero();
        if ~ok
            enterFault(['USB zero write failed: ' msg],true,false);
        else
            setStatus([reason ' - waiting for fresh sensor values'],amber);
        end
        refreshControls();
        % A MATLAB timer error may have stopped the timer. User retry can restart it.
        try
            if isvalid(tm) && strcmp(get(tm,'Running'),'off'), start(tm); end
        catch ME
            enterFault(['Timer restart failed: ' ME.message],true,false);
        end
    end
    function captureBlack(~,~), capture(true); end
    function captureWhite(~,~), capture(false); end
    function capture(isBlack)
        if fault || active || ~strcmp(selectedMode(),'line') || numel(rwin)<5 || ...
                ~isfinite(lastColorRead) || toc(clock)-lastColorRead>c.maxGap
            setStatus('Disarm and wait for five fresh line readings.',amber); return
        end
        if isBlack, c.black=median(rwin); else, c.white=median(rwin); end
        set(calLabel,'String',calText());
        setStatus('Calibration captured. Move sensor to the other surface.',cyan);
    end
    function startRun(~,~)
        if ~canArm()
            setStatus('Resolve USB or timing fault before starting.',amber); return
        end
        if strcmp(selectedMode(),'line') && (~isfinite(c.black) || ~isfinite(c.white) || c.white-c.black<10)
            setStatus('Calibrate: white must be at least 10% brighter than black.',amber); return
        end
        % Arm with zero references; only the next fresh reading may start motion.
        [ok,msg]=sendZero();
        if ~ok, enterFault(['USB zero write failed: ' msg],true,false); return; end
        state=[]; runUsed=0; runCounting=false; lastSend=toc(clock); lastUpdate=NaN; active=true;
        sensorReady=false;
        refreshControls();
        setStatus('Armed - waiting for fresh sensor data',amber);
    end
    function stopRun(~,~)
        disarm('Disarmed - balancing requested');
    end
    function [ok,msg]=sendZero()
        ok=false; msg='';
        try
            ev3V1Send(io,0,0,c.includeNull);
            ok=true;
            if isgraphics(f), set(commandLabel,'String','Speed ref: 0   |   Steer ref: 0'); end
        catch ME
            msg=ME.message;
            if isgraphics(f), set(commandLabel,'String','Zero reference not confirmed - stop on brick if necessary'); end
        end
    end
    function disarm(msg)
        active=false; state=[]; lastSend=NaN; runCounting=false;
        [ok,writeMsg]=sendZero();
        if ~ok
            enterFault(['USB zero write failed: ' writeMsg],true,false); return
        end
        refreshControls();
        if fault
            if paused, setStatus('Disarmed - read paused; press RETRY SENSOR',amber);
            else, setStatus('Disarmed - timing recovery',amber); end
        else
            setStatus(msg,cyan);
        end
    end
    function enterFault(msg,pauseRead,requestZero)
        % Hard transport/timing failure: disarm and never resume automatically.
        wasActive=active; wasFault=fault;
        active=false; state=[]; lastSend=NaN; lastColorRead=NaN; runCounting=false;
        lastUpdate=NaN; rwin=[]; sensorReady=false;
        fault=true; paused=pauseRead; retryAt=toc(clock)+retryDelay;
        if requestZero && (wasActive || ~wasFault)
            [ok,writeMsg]=sendZero();
            if ~ok
                paused=true;
                msg=[msg ' | Zero write failed: ' writeMsg];
            end
        end
        if ~strcmp(msg,lastFault), fprintf(2,'EV3 V2: %s\n',msg); end
        lastFault=msg;
        if ~isgraphics(f), return; end
        if contains(msg,'no valid echo','IgnoreCase',true)
            set(distanceLabel,'String','Distance: no echo');
        else
            set(distanceLabel,'String','Distance: unavailable');
        end
        set(reflectionLabel,'String','Waiting for fresh data');
        % Full detail remains in the Command Window; show a concise error in GUI.
        shown=msg;
        if numel(shown)>145, shown=[shown(1:142) '...']; end
        set(faultLabel,'String',shown,'ForegroundColor',amber);
        if paused
            setStatus('Stopped - check USB / sensor, then press RETRY SENSOR',red);
        else
            setStatus('Stopped - retrying timing automatically; motion disarmed',amber);
        end
        refreshControls();
    end
    function tick(~,~)
        if closing || paused || toc(clock)<retryAt, return; end
        try
            nowT=toc(clock);
            % Charge only time for which the preceding command had valid data.
            % Waiting for a sensor does not consume the adjustable run limit.
            if active && runCounting && runUsed+nowT-lastSend>=c.runSeconds
                disarm('Run limit reached - stopped'); return
            end
            if active && nowT-lastSend>c.maxGap
                enterFault('Control update gap exceeded limit.',false,true); return
            end
            m=selectedMode();
            if strcmp(m,'line')
                if c.lineGuard, which='both'; else, which='color'; end
            else
                which='sonar';
            end
            % A correctly framed reply with an invalid/missing sensor is not
            % a USB failure. Keep the timer and user arming state alive.
            sensorMsg=''; readClock=tic;
            try
                [s,rtt]=ev3V2Read(io,c,which);
            catch ME
                if ~strcmp(ME.identifier,'EV3:V2Sensor'), rethrow(ME); end
                s=struct('distance',NaN,'reflectance',NaN);
                rtt=toc(readClock);
                sensorMsg=ME.message;
            end
            nowT=toc(clock);
            if isnan(lastUpdate), dt=c.period; else, dt=nowT-lastUpdate; end
            lastUpdate=nowT;
            set(rateLabel,'String',sprintf('Update: %.1f Hz    USB request/reply: %.0f ms',1/max(dt,eps),1000*rtt));
            % Sensor waiting does not relax timing or transport protections.
            if rtt>c.maxReadTime
                enterFault(sprintf('Slow sensor response (%.0f ms).',1000*rtt),false,true); return
            end
            if active && (nowT-lastSend>c.maxGap || dt>c.maxGap)
                enterFault('Control update too slow.',false,true); return
            end
            if active && runCounting
                runUsed=runUsed+nowT-lastSend;
            end
            if active && runUsed>=c.runSeconds
                disarm('Run limit reached - stopped'); return
            end
            [ready,reason]=ev3V2SensorStatus(m,s,c);
            if ~isempty(sensorMsg), ready=false; reason=sensorMsg; end
            wasReady=sensorReady; recovered=fault; sensorReady=ready;
            % Calibration can use a valid color measurement even without echo.
            if isfinite(s.reflectance) && s.reflectance>=0 && s.reflectance<=100
                if ~isfinite(lastColorRead) || nowT-lastColorRead>c.maxGap, rwin=[]; end
                lastColorRead=nowT;
                rwin=[rwin s.reflectance];
                rwin=rwin(max(1,numel(rwin)-4):end);
            else
                lastColorRead=NaN; rwin=[];
            end
            if ready
                if any(strcmp(m,{'follow','follow-proportional'}))
                    set(distanceLabel,'String',sprintf('Distance: %.1f / %.1f cm',s.distance,c.targetCm));
                    set(reflectionLabel,'String',sprintf('Distance error: %+.1f cm',s.distance-c.targetCm));
                elseif any(strcmp(m,{'obstacle','obstacle-proportional'}))
                    set(distanceLabel,'String',sprintf('Distance: %.1f cm',s.distance));
                    set(reflectionLabel,'String',sprintf('Stop distance: %.1f cm',c.stopCm));
                else
                    if isfinite(s.distance), set(distanceLabel,'String',sprintf('Distance: %.1f cm',s.distance));
                    else, set(distanceLabel,'String','Ultrasonic guard off'); end
                    set(reflectionLabel,'String',sprintf('Reflection: %.1f %%',s.reflectance));
                end
                set(faultLabel,'String','');
            else
                % Never use stale measurements or a stale line derivative.
                state=[];
                set(distanceLabel,'String','Sensor: waiting for valid data');
                set(reflectionLabel,'String','No motion reference');
                shown=reason;
                if numel(shown)>145, shown=[shown(1:142) '...']; end
                set(faultLabel,'String',shown,'ForegroundColor',amber);
            end
            if fault
                % A timely, correctly framed response (even with no target)
                % plus a successful zero write proves recovery of transport.
                % Hard-fault recovery always leaves the robot DISARMED.
                [ok,msg]=sendZero();
                if ~ok, enterFault(['USB zero write failed: ' msg],true,false); return; end
                fault=false; paused=false; lastFault='';
            end
            if ~active
                if ready
                    % Keep explicit stop/obstacle status when still disarmed.
                    if ~wasReady || recovered
                        setStatus('Ready - press Start to move',green);
                    end
                else
                    setStatus('Disarmed - waiting for valid sensor data; Start available',amber);
                end
                refreshControls(); return
            end
            if ready
                [speed,steer,state,msg,done]=ev3V2Step(m,s,c,state,dt);
                if done, disarm(msg); return; end
            else
                % Repeat both zero references at the normal cadence while armed.
                % Fresh valid input will resume operation without another Start.
                speed=0; steer=0; msg='Armed - waiting for sensor; balancing';
            end
            ev3V1Send(io,speed,steer,c.includeNull);
            sentT=toc(clock);
            if runCounting, runUsed=runUsed+sentT-nowT; end
            if sentT-nowT>c.maxGap || sentT-lastSend>c.maxGap
                enterFault('USB send too slow.',false,true); return
            end
            lastSend=sentT; runCounting=ready;
            set(commandLabel,'String',sprintf('Speed ref: %.1f / %.0f    |    Steer ref: %.1f / %.0f    |    %.1f s valid run left', ...
                speed,c.maxSpeed,steer,c.maxSteer,max(0,c.runSeconds-runUsed)));
            if ready, setStatus(msg,green); else, setStatus(msg,amber); end
            refreshControls();
        catch ME
            % All remaining read/write/protocol or software errors are hard
            % faults. They require a deliberate retry/re-arm, not auto-motion.
            enterFault(ME.message,true,true);
        end
    end
    function timerFault(~,~)
        if closing || ~isgraphics(f), return; end
        enterFault('MATLAB timer error. Press Retry Sensor to restart.',true,true);
    end
    function key(~,event)
        if strcmp(event.Key,'escape'), stopRun([],[]); end
    end
    function closeGui(~,~)
        if closing, return; end
        closing=true; active=false;
        try, stop(tm); delete(tm); catch, end
        [ok,msg]=sendZero();
        if ~ok, warning('EV3 V2: zero not confirmed: %s',msg); end
        if isgraphics(f), delete(f); end
    end
end
