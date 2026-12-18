function testEV3V1Offline()
% Run without a brick. Checks the MATLAB packet/API logic, not the EV3 compiler.
expected=uint8([16 0 1 0 129 158 5 77 79 86 69 0 4 0 0 0 128 63]);
assert(isequal(ev3V1Packet('MOVE',1,1,true),expected));
p=ev3V1Packet('MOVE',1,1,false);
assert(p(7)==4 && p(12)==0 && numel(p)==18);
mock=EV3V1MockIO();
for speed=[-150 -100 -50 -20 0 20 50 100 150]
    for steer=[-30 -10 0 10 30]
        ev3V1Send(mock,speed,steer);
        [a,x]=decode(mock.Packets{end-1});[b,y]=decode(mock.Packets{end});
        assert(strcmp(a,'V1_SPEED') && strcmp(b,'V1_STEER') && x==speed && y==steer);
    end
end
n=numel(mock.Packets);
try
    ev3V1Send(mock,151,0);
    error('EV3V1Test:ExpectedRejection','Invalid speed was not rejected.');
catch ME
    assert(~strcmp(ME.identifier,'EV3V1Test:ExpectedRejection'));
end
assert(numel(mock.Packets)==n);
try
    ev3V1Send(mock,-151,0);
    error('EV3V1Test:ExpectedRejection','Invalid negative speed was not rejected.');
catch ME
    assert(~strcmp(ME.identifier,'EV3V1Test:ExpectedRejection'));
end
assert(numel(mock.Packets)==n);
ev3V1DriveFor(mock,150,30,0.6);
[a,x]=decode(mock.Packets{end-1});[b,y]=decode(mock.Packets{end});
assert(x==0 && y==0);
ev3V1DriveFor(mock,10,5,0.6);
[a,x]=decode(mock.Packets{end-1});[b,y]=decode(mock.Packets{end});
assert(strcmp(a,'V1_SPEED') && strcmp(b,'V1_STEER') && x==0 && y==0);
fprintf('PASS: packet bytes, 45 speed/steering pairs, invalid-value rejection, timed-drive cleanup.\n');
fprintf('Brick compilation, watchdog and physical movement still require hardware testing.\n');
end
function [name,value]=decode(p)
assert(double(p(1))+256*double(p(2))==numel(p)-2);
assert(p(5)==129 && p(6)==158);
L=double(p(7));assert(p(7+L)==0);
name=char(p(8:6+L));
assert(isequal(p(8+L:9+L),uint8([4 0])));
bytes=p(10+L:13+L);
[~,~,endian]=computer;if endian=='B',bytes=fliplr(bytes);end
value=double(typecast(uint8(bytes),'single'));
end
