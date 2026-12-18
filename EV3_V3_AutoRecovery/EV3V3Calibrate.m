function EV3V3Calibrate(io)
% Live recovery-arm calibration. Support robot; stop ALL brick programs.
% Positive travel means deployment: B physical encoder decreases, C increases.
if nargin<1||isempty(io),error('Pass your USB object: EV3V3Calibrate(io)');end
tags={'EV3V2Dashboard','EV3V1Panel','EV3V3Calibration'};
for k=1:numel(tags)
    if ~isempty(findall(groot,'Type','figure','Tag',tags{k})),error('Close all other V1/V2/V3 windows first.');end
end
ports={'B','C'}; dirSign=[-1 1];
home=[NaN NaN];origin=[NaN NaN];current=[NaN NaN];
busy=false;closing=false;paused=false;failures=0;lastT=NaN;lastData=[];clock=tic;
pts=[];hist=zeros(0,2);
bg=[.065 .083 .115];panel=[.15 .19 .24];fg=[.94 .95 .98];green=[.33 .88 .65];amber=[1 .78 .38];muted=[.67 .74 .82];cyan=[.34 .8 .9];
f=figure('Name','EV3 V3 | Live arm calibration','Tag','EV3V3Calibration','NumberTitle','off', ...
    'MenuBar','none','ToolBar','none','Resize','off','Color',bg,'Position',[30 30 970 680], ...
    'CloseRequestFcn',@closeGui);
label([20 643 925 30],'V3  |  RECOVERY ARM CALIBRATION',19);
confirm=uicontrol(f,'Style','checkbox','String','Robot supported; all brick programs and LEGO editor stopped', ...
    'Position',[20 607 925 30],'BackgroundColor',bg,'ForegroundColor',fg,'Value',0,'Callback',@confirmChanged,'FontSize',11);
label([20 570 105 27],'Encoder reader',10);
source=uicontrol(f,'Style','popupmenu','String',{'INPUT_DEVICE (recommended)','OUTPUT_READ (alternate)'}, ...
    'Position',[137 571 252 27],'BackgroundColor',panel,'ForegroundColor',fg,'Callback',@sourceChanged,'FontSize',10);
retry=button([400 571 125 27],'Retry monitor',@retryMonitor);
label([545 570 84 26],'Jog power',10);
power=edit([632 571 55 27],'15',@refresh);
label([700 570 132 26],'Pulse length (ms)',10);
pulse=edit([835 571 55 27],'120',@refresh);
label([20 540 930 23],'Power 10-25  |  pulse 60-250 ms  |  firmware stops after each jog',10);
telemetry=label([20 511 930 27],'Confirm the supported/stopped checkbox to start live reads.',11);
set(telemetry,'ForegroundColor',amber);
readout=gobjects(2,1); target=gobjects(2,1); buttons=gobjects(2,4);
for k=1:2
    y=410-106*(k-1);
    if k==1, title='B  FRONT  |  deploy negative';else,title='C  REAR  |  deploy positive';end
    h=label([20 y+72 620 25],title,13);set(h,'FontWeight','bold','ForegroundColor',cyan);
    readout(k)=label([20 y+42 930 27],'Encoder -- | Stowed -- | Travel -- | Remaining --',13);
    set(readout(k),'BackgroundColor',panel);
    if k==1,n='DEPLOY (-)';r='RETRACT (+)';else,n='DEPLOY (+)';r='RETRACT (-)';end
    buttons(k,1)=button([20 y+7 135 28],n,@(src,e)jog(k,1));
    buttons(k,2)=button([162 y+7 135 28],r,@(src,e)jog(k,-1));
    buttons(k,3)=button([304 y+7 154 28],'Record stowed',@(src,e)capture(k,false));
    buttons(k,4)=button([465 y+7 192 28],'Capture travel',@(src,e)capture(k,true));
    label([667 y+7 141 26],'Target travel (deg)',10);
    target(k)=edit([814 y+7 112 28],'',@refresh);
end
ax=axes('Parent',f,'Units','pixels','Position',[65 153 865 132],'Color',panel, ...
    'XColor',muted,'YColor',muted,'GridColor',muted,'NextPlot','add','Box','on');
grid(ax,'on');xlabel(ax,'Elapsed time (s)','Color',fg);ylabel(ax,'Deploy travel (deg)','Color',fg);
lines(1)=plot(ax,NaN,NaN,'Color',cyan,'LineWidth',1.8);
lines(2)=plot(ax,NaN,NaN,'Color',amber,'LineWidth',1.8);
lg=legend(ax,lines,{'B front','C rear'},'Location','northwest');set(lg,'Color',panel,'TextColor',fg);
manual=uicontrol(f,'Style','checkbox','String','Fallback: I measured both travel values separately and returned BOTH arms to stowed', ...
    'Position',[20 89 930 24],'BackgroundColor',bg,'ForegroundColor',fg,'Value',0,'Callback',@manualChanged,'FontSize',10);
create=button([20 42 460 38],'GENERATE CALIBRATED .EV3',@generate);
set(create,'ForegroundColor',green,'FontWeight','bold');
stopButton=button([494 42 456 38],'STOP BOTH ARMS',@stopBoth);set(stopButton,'BackgroundColor',[.45 .12 .16]);
status=label([20 4 930 34],'Enter measured positive travel magnitudes, or capture them live.',10);
tm=timer('ExecutionMode','fixedSpacing','Period',.20,'BusyMode','drop','TimerFcn',@poll,'ErrorFcn',@timerFault);
refresh();start(tm);

    function h=label(p,str,n)
        h=uicontrol(f,'Style','text','Position',p,'String',str,'FontSize',n, ...
            'HorizontalAlignment','left','ForegroundColor',fg,'BackgroundColor',bg);
    end
    function h=button(p,str,cb)
        h=uicontrol(f,'Style','pushbutton','Position',p,'String',str,'Callback',cb,'FontSize',10, ...
            'BackgroundColor',panel,'ForegroundColor',fg);
    end
    function h=edit(p,str,cb)
        h=uicontrol(f,'Style','edit','Position',p,'String',str,'Callback',cb,'FontSize',11, ...
            'BackgroundColor',panel,'ForegroundColor',fg);
    end
    function d=targets()
        d=[str2double(get(target(1),'String')) str2double(get(target(2),'String'))];
    end
    function tf=validTargets(d)
        tf=all(isfinite(d))&&isreal(d)&&all(d>=10 & d<=360 & d==round(d));
    end
    function str=num(v,sign)
        if ~isfinite(v),str='--';elseif sign,str=sprintf('%+.0f',v);else,str=sprintf('%.0f',v);end
    end
    function msg(s)
        if isgraphics(f),set(status,'String',s);end
    end
    function refresh(varargin)
        if closing||~isgraphics(f),return;end
        ready=logical(get(confirm,'Value'))&&~busy;
        if ready,en='on';else,en='off';end
        b=buttons(:,1:2);set(b(:),'Enable',en);set([retry source],'Enable',en);
        set(manual,'Enable',en);
        set([power; pulse; target(:)], 'Enable', en);
        live=ready&&~get(manual,'Value')&&~paused;
        if live,en2='on';else,en2='off';end
        b=buttons(:,3:4);set(b(:),'Enable',en2);
        d=targets();travel=dirSign.*(current-home);
        for j=1:2
            set(readout(j),'String',sprintf('Encoder %s deg    |    Stowed %s    |    Travel %s    |    Remaining %s', ...
                num(current(j),true),num(home(j),true),num(travel(j),true),num(d(j)-travel(j),true)));
        end
        ok=ready&&validTargets(d)&&(get(manual,'Value')||all(isfinite(home)));
        if ok,set(create,'Enable','on');else,set(create,'Enable','off');end
    end
    function confirmChanged(~,~)
        if ~get(confirm,'Value')
            stopBestEffort();paused=false;failures=0;current(:)=NaN;lastT=NaN;
            set(telemetry,'String','Monitor disabled. Confirm supported/stopped to start.','ForegroundColor',amber);
        else
            paused=false;failures=0;poll([],[]);
        end
        refresh();
    end
    function sourceChanged(~,~)
        home(:)=NaN;origin(:)=NaN;current(:)=NaN;lastT=NaN;pts=[];hist=zeros(0,2);
        set(lines(1),'XData',NaN,'YData',NaN);set(lines(2),'XData',NaN,'YData',NaN);
        paused=false;failures=0;msg('Reader changed. Re-record stowed positions before generation.');
        poll([],[]);refresh();
    end
    function manualChanged(~,~)
        if get(manual,'Value')
            current(:)=NaN;
            set(telemetry,'String','Manual measured-value mode: live reads paused, no fabricated angles.','ForegroundColor',amber);
            msg('Use actual signed motor-shaft measurements from EV3 Port View; enter positive magnitudes.');
        else
            paused=false;failures=0;lastT=NaN;poll([],[]);
        end
        refresh();
    end
    function retryMonitor(~,~)
        if ~get(confirm,'Value')||busy,return;end
        set(manual,'Value',0);paused=false;failures=0;lastT=NaN;
        try,if isvalid(tm)&&strcmp(get(tm,'Running'),'off'),start(tm);end;catch,end
        poll([],[]);refresh();
    end
    function poll(~,~)
        if closing||busy||paused||~isgraphics(f)||~get(confirm,'Value')||get(manual,'Value'),return;end
        busy=true;
        cleanup=onCleanup(@release); %#ok<NASGU>
        try
            readNow();
        catch ME
            readFailure(ME);
        end
    end
    function readNow()
        if get(source,'Value')==1,action='monitor';else,action='monitor-output';end
        v=ev3V3ArmIO(io,action);t=toc(clock);
        if isfinite(lastT)&&t>lastT,hz=1/(t-lastT);else,hz=NaN;end
        lastT=t;lastData=v;current=v.angle;failures=0;paused=false;
        for i=1:2
            if ~isfinite(origin(i))&&isfinite(current(i)),origin(i)=current(i);end
        end
        relative=dirSign.*(current-origin);
        pts=[pts t];hist=[hist;relative]; %#ok<AGROW>
        if numel(pts)>150,pts=pts(end-149:end);hist=hist(end-149:end,:);end
        set(lines(1),'XData',pts,'YData',hist(:,1).');
        set(lines(2),'XData',pts,'YData',hist(:,2).');
        xlim(ax,[max(0,t-30),max(30,t+.1)]);
        if strcmp(v.method,'INPUT_DEVICE')
            extra=sprintf('type B=%s C=%s (7=large, 8=medium)',num(v.motorType(1),false),num(v.motorType(2),false));
        else
            extra=sprintf('speed B=%s C=%s',num(v.speed(1),true),num(v.speed(2),true));
        end
        str=sprintf('%s | valid B=%d C=%d | %s | %.1f Hz | %.0f ms | counter %d', ...
            v.method,v.valid(1),v.valid(2),extra,hz,v.rtt*1000,v.counter);
        if all(v.valid),tone=green;else,tone=amber;end
        set(telemetry,'String',str,'ForegroundColor',tone);
    end
    function readFailure(ME)
        current(:)=NaN;lastData=[];failures=failures+1;lastT=NaN;
        if failures>=3
            paused=true;prefix='MONITOR PAUSED - Retry or change reader. ';
        else
            prefix=sprintf('Read error %d/3 - ',failures);
        end
        set(telemetry,'String',[prefix ME.message],'ForegroundColor',amber);
        fprintf(2,'V3 encoder: %s\n',ME.message);
    end
    function timerFault(~,~)
        if closing||~isgraphics(f),return;end
        paused=true;current(:)=NaN;busy=false;
        set(telemetry,'String','MATLAB timer error. Stop/close window and retry.','ForegroundColor',amber);refresh();
    end
    function release()
        busy=false;refresh();
    end
    function jog(k,sgn)
        if busy||~get(confirm,'Value'),return;end
        busy=true;refresh();cleanup=onCleanup(@release); %#ok<NASGU>
        try
            p=round(str2double(get(power,'String')));ms=round(str2double(get(pulse,'String')));
            assert(isfinite(p)&&p>=10&&p<=25,'Jog power must be 10-25.');
            assert(isfinite(ms)&&ms>=60&&ms<=250,'Pulse length must be 60-250 ms.');
            ev3V3ArmIO(io,'jog',ports{k},sgn*dirSign(k)*p,ms);
            pause(ms/1000+.06);
            if closing||~isgraphics(f),return;end
            ev3V3ArmIO(io,'stop',ports{k});
            msg(sprintf('%s jog complete. Check linkage clearance before another pulse.',ports{k}));
            if ~paused&&~get(manual,'Value')
                try,readNow();catch ME,readFailure(ME);end
            end
        catch ME
            stopBestEffort();msg(ME.message);
        end
    end
    function capture(k,dep)
        if busy||~get(confirm,'Value')||paused||get(manual,'Value'),return;end
        busy=true;refresh();cleanup=onCleanup(@release); %#ok<NASGU>
        try
            readNow();
            assert(isfinite(current(k)),'No valid encoder data for %s.',ports{k});
            if dep
                assert(isfinite(home(k)),'Record the stowed position first.');
                travel=round(dirSign(k)*(current(k)-home(k)));
                assert(travel>=10&&travel<=360,'Expected 10..360 deg deployment in the indicated direction.');
                set(target(k),'String',sprintf('%d',travel));
                msg(sprintf('%s: captured %d deg travel (signed %+d).',ports{k},travel,dirSign(k)*travel));
            else
                home(k)=current(k);origin(k)=home(k);
                pts=[];hist=zeros(0,2);
                set(lines(1),'XData',NaN,'YData',NaN);set(lines(2),'XData',NaN,'YData',NaN);
                msg(sprintf('%s stowed recorded. Jog DEPLOY to the real support position.',ports{k}));
            end
        catch ME
            msg(ME.message);
        end
    end
    function generate(~,~)
        if busy||~get(confirm,'Value'),return;end
        busy=true;refresh();cleanup=onCleanup(@release); %#ok<NASGU>
        try
            d=targets();assert(validTargets(d),'Enter a measured integer magnitude 10..360 deg for each arm.');
            if ~get(manual,'Value')
                readNow();
                assert(all(isfinite(current))&&all(isfinite(home))&&all(abs(current-home)<=5), ...
                    'Return both arms within 5 deg of their recorded stowed positions first.');
            end
            out=EV3V3Configure(-d(1),d(2));
            msg(sprintf('Saved %s | B=%+d deg, C=%+d deg. Close GUI before downloading.',out,-d(1),d(2)));
        catch ME
            msg(ME.message);
        end
    end
    function stopBoth(~,~)
        stopBestEffort();msg('Stop requested for both arms.');
    end
    function stopBestEffort()
        try,ev3V3ArmIO(io,'stop','BC');catch ME,fprintf(2,'V3 stop: %s\n',ME.message);end
    end
    function closeGui(~,~)
        closing=true;
        try,stop(tm);delete(tm);catch,end
        stopBestEffort();
        if isgraphics(f),delete(f);end
    end
end
