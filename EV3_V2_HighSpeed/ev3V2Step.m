function [speed,steer,state,status,done] = ev3V2Step(mode,s,c,state,dt)
% High-level control only. No gyro reads, no motor power writes.
% A fresh valid reading is required before every nonzero reference.
if isempty(state), state=struct('prev',NaN,'derivative',0,'lost',0); end
limits=ev3V1Limits();
c.maxSpeed=max(0,min(limits.maxSpeed,c.maxSpeed));
c.maxSteer=max(0,min(limits.maxSteer,c.maxSteer));
speed=0; steer=0; done=false; status='Balancing';
if ~isfinite(dt) || dt<=0 || dt>c.maxGap
    done=true; status='Timing fault'; return
end
mode=lower(char(mode));
isFollow=any(strcmp(mode,{'follow','follow-proportional'}));
isObstacle=any(strcmp(mode,{'obstacle','obstacle-proportional'}));
needSonar=isObstacle || isFollow || (strcmp(mode,'line') && c.lineGuard);
[ready,reason]=ev3V2SensorStatus(mode,s,c);
if ~ready
    state=[]; status=reason; return % Zero references, keep armed.
end
if needSonar
    if ~isFollow && s.distance<=c.stopCm
        done=true; status='Obstacle / too close - stopped'; return
    end
end
switch mode
    case 'obstacle'
        % Constant approach reference, zero and disarm at the threshold above.
        speed=c.maxSpeed;
        status='Fixed-speed obstacle approach';
    case 'obstacle-proportional'
        % Previous distance-dependent approach remains available.
        speed=min(c.maxSpeed, max(0,c.followKp*(s.distance-c.stopCm)));
        status='Proportional obstacle approach';
    case 'follow'
        % Fixed reaction mode. Distance selects direction ONLY, not magnitude.
        % Speed and steering stay constant outside the symmetric deadband.
        e=s.distance-c.targetCm;
        if abs(e)<=c.distanceDeadband || c.maxSpeed==0
            status='Holding distance';
        else
            speed=sign(e)*c.maxSpeed;
            steer=max(-c.maxSteer,min(c.maxSteer,c.followSteer));
            if speed>0
                status='Fixed reaction: forward';
            else
                status='Fixed reaction: backward';
            end
        end
    case 'follow-proportional'
        e=s.distance-c.targetCm;
        % Prior V2 signed proportional distance control, preserved as an option.
        if abs(e)<=c.distanceDeadband || c.maxSpeed==0 || c.followKp==0
            status='Holding distance';
        else
            magnitude=max(c.followMinSpeed,c.followKp*abs(e));
            speed=sign(e)*min(c.maxSpeed,magnitude);
            steer=max(-c.maxSteer,min(c.maxSteer,c.followSteer));
            if speed>0
                status='Following target: forward';
            else
                status='Following target: backward';
            end
        end
    case 'line'
        if ~isfinite(c.black) || ~isfinite(c.white) || c.white-c.black<10
            done=true; status='Calibrate black and white first'; return
        end
        a=s.reflectance;
        e=2*(a-(c.black+c.white)/2)/(c.white-c.black);
        e=max(-1.5,min(1.5,e));
        if abs(e)>=0.9
            state.lost=state.lost+dt;
        else
            state.lost=0;
        end
        if state.lost>=c.lineLostSeconds
            done=true; status='Line edge lost - stopped'; return
        end
        if isnan(state.prev), rawD=0; else, rawD=(e-state.prev)/dt; end
        state.derivative=0.7*state.derivative+0.3*rawD;
        state.prev=e;
        steer=c.lineSign*(c.lineKp*e+c.lineKd*state.derivative);
        steer=max(-c.maxSteer,min(c.maxSteer,steer));
        speed=min(c.maxSpeed,c.lineSpeed)*max(0.35,1-0.6*abs(e));
        status='Following line edge';
    otherwise
        done=true; status='Monitor only';
end
end
