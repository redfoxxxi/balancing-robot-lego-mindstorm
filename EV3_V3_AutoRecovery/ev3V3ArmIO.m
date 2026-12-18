function value = ev3V3ArmIO(io,action,port,power,ms)
% Exclusive USB arm calibration, with NO other brick program running.
% Primary monitor: INPUT_DEVICE GET_TYPEMODE and READY_SI on motor inputs
% B=17, C=18. Legacy alternate: OUTPUT_READ on motor indexes B=1, C=2.
% Motor commands are timed, bounded B/C-only pulses; never command A/D.
if nargin<3, port='B'; end
if nargin<4, power=15; end
if nargin<5, ms=120; end
action=lower(char(action));
port=upper(char(port));
if any(strcmp(action,{'monitor','monitor-output'})), ports='BC';else,ports=port;end
assert(any(strcmp(ports,{'B','C','BC'})),'Only recovery motors B/C allowed.');
persistent counter
if isempty(counter), counter=52000; end
counter=52000+mod(counter-52000+1,8000);
switch action
    case {'read','read-output','monitor','monitor-output'}
        legacy=contains(action,'output');
        n=numel(ports);ops=uint8([]);
        if legacy, stride=5;else,stride=6;end
        for k=1:n
            idx=double(ports(k))-double('A'); g=stride*(k-1);
            if legacy
                % OUTPUT_READ: speed at global offset g+4; count at g.
                ops=[ops uint8([168 0 idx 96+g+4 96+g])]; %#ok<AGROW>
            else
                % Equivalent motor input indexes: A=16,B=17,C=18,D=19.
                motorPort=16+idx;
                % GET_TYPEMODE then READY_SI: type 0=unchanged, mode 0=degrees.
                ops=[ops uint8([153 5 0 motorPort 96+g 97+g ...
                    153 29 0 motorPort 0 0 1 98+g])]; %#ok<AGROW>
            end
        end
        [data,rtt]=request(io,counter,n*stride,ops);
        value=struct('angle',nan(1,n),'motorType',nan(1,n),'mode',nan(1,n), ...
            'speed',nan(1,n),'valid',false(1,n),'rtt',rtt,'counter',counter);
        if legacy,value.method='OUTPUT_READ';else,value.method='INPUT_DEVICE';end
        for k=1:n
            g=stride*(k-1);
            if legacy
                value.angle(k)=le32(data(g+1:g+4),'int32');
                value.speed(k)=double(typecast(data(g+5),'int8'));
                value.valid(k)=isfinite(value.angle(k)) && abs(value.angle(k))<2^30 && ...
                    abs(value.speed(k))<=100;
            else
                value.motorType(k)=double(data(g+1));value.mode(k)=double(data(g+2));
                value.angle(k)=le32(data(g+3:g+6),'single');
                value.valid(k)=any(value.motorType(k)==[7 8]) && isfinite(value.angle(k)) && ...
                    abs(value.angle(k))<2^30;
            end
            if ~value.valid(k),value.angle(k)=NaN;end
        end
        if startsWith(action,'read')
            assert(value.valid(1),'EV3:V3Encoder','Motor %s returned no valid angle (type %.0f).',port,value.motorType(1));
            value=value.angle(1);
        end
    case 'jog'
        assert(numel(port)==1,'Select one arm for a jog.');
        validateattributes(power,{'numeric'},{'scalar','integer','real','finite'});
        validateattributes(ms,{'numeric'},{'scalar','integer','real','finite','>=',60,'<=',250});
        assert(abs(power)>=10 && abs(power)<=25,'Jog power must be +/-10..25.');
        idx=double(port)-double('A');mask=2^idx;
        if ms<=127, duration=uint8([129 ms]);else,duration=uint8([130 mod(ms,256) floor(ms/256)]);end
        % Firmware-timed power pulse, brake at completion.
        command=[uint8([173 0 mask mod(power,64) 0]) duration uint8([0 1])];
        io.write(packet(counter,128,0,command));value=[];
    case 'stop'
        mask=sum(2.^(double(ports)-double('A')));
        io.write(packet(counter,128,0,uint8([163 0 mask 1])));value=[];
    otherwise
        error('Invalid arm IO operation.');
end
end

function [data,rtt]=request(io,id,globals,ops)
t=tic;io.write(packet(id,0,globals,ops));last='no reply';
for j=1:3
    try,raw=io.read();catch ME,error('EV3:V3Reply','USB read failed (expected %d). %s',id,ME.message);end
    x=double(raw(:).');
    assert(isreal(x)&&all(isfinite(x))&&all(x==fix(x))&&all(x>=-128 & x<=255), ...
        'EV3:V3Reply','USB response contains non-byte values.');
    b=uint8(mod(x,256));
    [q,matched,unrelated]=frame(b,id);
    if numel(q)>=5
        last=sprintf('got counter %d, length %d, status 0x%02X, raw %s', ...
            double(q(3))+256*double(q(4)),double(q(1))+256*double(q(2)),q(5),hex(b));
    else
        last=['short/empty reply: ' hex(b)];
    end
    if matched
        assert(q(5)==2,'EV3:V3Reply','EV3 rejected encoder command. %s',last);
        assert(numel(q)==5+globals,'EV3:V3Reply','Wrong encoder reply size (expected %d bytes). %s',5+globals,last);
        data=q(6:end);rtt=toc(t);return
    end
    if ~unrelated||toc(t)>.4,break;end
end
error('EV3:V3Reply','No matching encoder reply (expected %d). %s',id,last);
end

function [q,matched,unrelated]=frame(b,want)
q=b;matched=false;unrelated=false;offsets=0;
if numel(b)>=6&&b(1)==0,offsets=[0 1];end
for offset=offsets
    a=b(offset+1:end);
    if numel(a)<5,continue;end
    n=double(a(1))+256*double(a(2));
    id=double(a(3))+256*double(a(4));
    if n<3||numel(a)<n+2||~ismember(a(5),uint8([2 3 4 5])),continue;end
    a=a(1:n+2);
    if id==want,q=a;matched=true;unrelated=false;return;end
    if ~unrelated,q=a;unrelated=true;end
end
end

function p=packet(id,typ,globals,command)
body=[uint8([mod(id,256) floor(id/256) typ globals 0]) command];
n=numel(body);p=[uint8([mod(n,256) floor(n/256)]) body];
end

function v=le32(b,typ)
[~,~,e]=computer;if e=='B',b=fliplr(b);end
v=double(typecast(b,typ));
end

function s=hex(b)
s=strtrim(sprintf('%02X ',b(1:min(32,numel(b)))));
if isempty(s),s='(empty)';end
end
