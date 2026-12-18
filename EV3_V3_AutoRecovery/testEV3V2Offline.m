function testEV3V2Offline()
c=ev3V2Config();
[p,n]=ev3V2SensorPacket(4,30,42);
assert(n==6);
assert(isequal(p,uint8([19 0 42 0 0 6 0 153 5 0 3 96 97 153 29 0 3 0 0 1 98])));
mock=EV3V2MockIO();
s=ev3V2Read(mock,c,'both');
assert(s.distance==40 && s.reflectance==50);
s=ev3V2Read(mock,c,'color'); assert(isnan(s.distance) && s.reflectance==50);
s=ev3V2Read(mock,c,'sonar'); assert(s.distance==40 && isnan(s.reflectance));
% Signed wire-byte values must be reinterpreted, not saturated.
mock.SignedBytes=true; mock.Distance=123.4;
s=ev3V2Read(mock,c,'sonar'); assert(abs(s.distance-123.4)<0.001);
mock.ReportPrefix=true;
s=ev3V2Read(mock,c,'sonar'); assert(abs(s.distance-123.4)<0.001);
% The first unrelated frame is discarded; only the real counter is accepted.
mock.StaleReplies=1;
s=ev3V2Read(mock,c,'sonar'); assert(abs(s.distance-123.4)<0.001 && mock.StaleReplies==0);
mock.SignedBytes=false; mock.ReportPrefix=false; mock.Distance=40;
mock.WrongCounter=true;
throws(@() ev3V2Read(mock,c,'both'));
mock.WrongCounter=false; mock.WrongType=true;
throws(@() ev3V2Read(mock,c,'both'));
throws(@() ev3V2SensorPacket(2,29,1));
s=struct('distance',40,'reflectance',50);
% Fixed reaction: different distance errors yield identical magnitudes.
f=c; f.targetCm=30; f.maxSpeed=75; f.maxSteer=30; f.followSteer=20;
f.followKp=0; f.followMinSpeed=150; % neither may affect fixed mode
for d=[34 40 60 100 200]
    s.distance=d;
    [v,w,~,~,done]=ev3V2Step('follow',s,f,[],0.1);
    assert(v==75 && w==20 && ~done);
end
for d=[0 5 10 20 26]
    s.distance=d;
    [v,w,~,~,done]=ev3V2Step('follow',s,f,[],0.1);
    assert(v==-75 && w==20 && ~done);
end
for d=[27 29 30 31 33]
    s.distance=d;
    [v,w,~,~,done]=ev3V2Step('follow',s,f,[],0.1);
    assert(v==0 && w==0 && ~done);
end
f.maxSpeed=150; s.distance=40;
[v,w,~,~,done]=ev3V2Step('follow',s,f,[],0.1);
assert(v==150 && w==20 && ~done);
f.maxSpeed=1000; s.distance=10;
[v,~,~,~,done]=ev3V2Step('follow',s,f,[],0.1);
assert(v==-150 && ~done);
f.maxSpeed=0;
[v,w,~,~,done]=ev3V2Step('follow',s,f,[],0.1);
assert(v==0 && w==0 && ~done);
f.maxSpeed=75; s.distance=255;
[v,w,st,~,done]=ev3V2Step('follow',s,f,struct('prev',1,'derivative',9,'lost',0.5),0.1);
assert(v==0 && w==0 && ~done && isempty(st));
s.distance=40;
[v,w,~,~,done]=ev3V2Step('follow',s,f,st,0.1);
assert(v==75 && w==20 && ~done);
s.distance=40;
[v,w,~,~,done]=ev3V2Step('follow',s,f,[],0.7);
assert(v==0 && w==0 && done);
% Prior proportional mode remains unchanged.
[v,w,~,~,done]=ev3V2Step('follow-proportional',s,c,[],0.1);
assert(v>0 && w==0 && ~done);
s.distance=35;
[v,~,~,~,done]=ev3V2Step('follow-proportional',s,c,[],0.1);
assert(v==0 && ~done);
% Close-target tracking must reverse, not disarm at the obstacle threshold.
s.distance=10;
[v,w,~,~,done]=ev3V2Step('follow-proportional',s,c,[],0.1);
assert(v<0 && w==0 && ~done);
% Live configuration changes, signed saturation, symmetric deadband,
% and minimum speed only when outside the deadband.
t=c; t.targetCm=15; t.maxSpeed=50; t.followKp=5; t.maxSteer=30; t.followSteer=30;
s.distance=100;
[v,w,~,~,done]=ev3V2Step('follow-proportional',s,t,[],0.1);
assert(v==50 && w==30 && ~done);
s.distance=1;
[v,w,~,~,done]=ev3V2Step('follow-proportional',s,t,[],0.1);
assert(v==-50 && w==30 && ~done);
% Experimental range, both directions, steering stays within 30.
h=t; h.maxSpeed=150; h.followKp=15; h.targetCm=30;
s.distance=50;
[v,w,~,~,done]=ev3V2Step('follow-proportional',s,h,[],0.1);
assert(v==150 && w==30 && ~done);
s.distance=10;
[v,w,~,~,done]=ev3V2Step('follow-proportional',s,h,[],0.1);
assert(v==-150 && w==30 && ~done);
h.maxSpeed=1000;
[v,~,~,~,done]=ev3V2Step('follow-proportional',s,h,[],0.1);
assert(v==-150 && ~done);
t.followKp=0.4; t.followMinSpeed=30; t.distanceDeadband=2; t.followSteer=-30;
s.distance=18;
[v,w,~,~,done]=ev3V2Step('follow-proportional',s,t,[],0.1);
assert(v==30 && w==-30 && ~done);
s.distance=12;
[v,w,~,~,done]=ev3V2Step('follow-proportional',s,t,[],0.1);
assert(v==-30 && w==-30 && ~done);
s.distance=14;
[v,w,~,~,done]=ev3V2Step('follow-proportional',s,t,[],0.1);
assert(v==0 && w==0 && ~done);
t.maxSpeed=20; s.distance=1;
[v,~,~,~,done]=ev3V2Step('follow-proportional',s,t,[],0.1);
assert(v==-20 && ~done);
t.maxSpeed=0;
[v,w,~,~,done]=ev3V2Step('follow-proportional',s,t,[],0.1);
assert(v==0 && w==0 && ~done);
% Fixed obstacle approach: the selected speed is independent of distance.
o=c; o.stopCm=30; o.maxSpeed=75; o.followKp=0; o.followSteer=30; o.maxSteer=30;
for d=[31 40 60 100 200]
    s.distance=d;
    [v,w,~,~,done]=ev3V2Step('obstacle',s,o,[],0.1);
    assert(v==75 && w==0 && ~done);
end
% True obstacle threshold disarms; missing measurements only wait.
for mode={'obstacle','obstacle-proportional'}
    for d=[30 29 0]
        s.distance=d;
        [v,w,~,~,done]=ev3V2Step(mode{1},s,o,[],0.1);
        assert(v==0 && w==0 && done);
    end
    for d=[-1 NaN Inf 255]
        s.distance=d;
        [v,w,st,~,done]=ev3V2Step(mode{1},s,o,[],0.1);
        assert(v==0 && w==0 && ~done && isempty(st));
    end
end
s.distance=60; o.maxSpeed=1000;
[v,w,~,~,done]=ev3V2Step('obstacle',s,o,[],0.1);
assert(v==150 && w==0 && ~done);
[v,w,~,~,done]=ev3V2Step('obstacle',s,o,[],0.7);
assert(v==0 && w==0 && done);
o.maxSpeed=0;
[v,w,~,~,done]=ev3V2Step('obstacle',s,o,[],0.1);
assert(v==0 && w==0 && ~done);
% Restore the old proportional approach as a selectable alternative.
o.maxSpeed=75; o.followKp=2;
s.distance=31;
[v,w,~,~,done]=ev3V2Step('obstacle-proportional',s,o,[],0.1);
assert(v==2 && w==0 && ~done);
s.distance=60;
[v,w,~,~,done]=ev3V2Step('obstacle-proportional',s,o,[],0.1);
assert(v==60 && w==0 && ~done);
s.distance=100;
[v,w,~,~,done]=ev3V2Step('obstacle-proportional',s,o,[],0.1);
assert(v==75 && w==0 && ~done);
s.distance=255;
[v,~,~,~,done]=ev3V2Step('follow-proportional',s,c,[],0.1);
assert(v==0 && ~done);
s.distance=50;
[v,~,~,~,done]=ev3V2Step('line',s,c,[],0.1);
assert(v==0 && done);
c.black=10; c.white=90;
% Invalid reflection or missing guard echo pauses and resets derivative state.
s.reflectance=NaN;
[v,w,st,~,done]=ev3V2Step('line',s,c,[],0.1);
assert(v==0 && w==0 && ~done && isempty(st));
s.reflectance=50; s.distance=255;
[v,w,~,~,done]=ev3V2Step('line',s,c,[],0.1);
assert(v==0 && w==0 && ~done);
u=c; u.lineGuard=false;
[v,w,~,~,done]=ev3V2Step('line',s,u,[],0.1);
assert(v>0 && w==0 && ~done);
s.distance=50;
[v,w,~,~,done]=ev3V2Step('line',s,c,[],0.1);
assert(v>0 && w==0 && ~done);
s.reflectance=70;
[~,w,~,~,done]=ev3V2Step('line',s,c,[],0.1);
assert(w>0 && ~done);
s.reflectance=10;
state=[];
for k=1:10
    [v,w,state,~,done]=ev3V2Step('line',s,c,state,0.1);
    if done, break; end
end
assert(done && v==0 && w==0);
[v,w,~,~,done]=ev3V2Step('follow-proportional',s,c,[],0.7);
assert(v==0 && w==0 && done);
fprintf('V2 offline assertions passed. Hardware tests still required.\n');
end
function throws(f)
caught=false;
try, f(); catch, caught=true; end
assert(caught,'Expected a rejected packet.');
end
