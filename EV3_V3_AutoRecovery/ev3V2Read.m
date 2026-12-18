function [s,elapsed] = ev3V2Read(io,c,which,verbose)
% One direct sensor request; strictly match the reply counter.
% Optional verbose=true prints wire diagnostics. No motor commands.
% Accommodates signed byte buffers and an optional leading zero HID report ID.
% At most 3 read attempts for well-framed unrelated replies; no duplicate send.
if nargin<2 || isempty(c), c=ev3V2Config(); end
if nargin<3, which='both'; end
if nargin<4, verbose=false; end
switch lower(char(which))
    case 'both', ports=[c.sonarPort c.colorPort]; types=[30 29];
    case 'sonar', ports=c.sonarPort; types=30;
    case 'color', ports=c.colorPort; types=29;
    otherwise, error('Unknown sensor selection.');
end
assert(c.sonarPort~=c.colorPort,'Sensor ports must differ.');
persistent counter
if isempty(counter), counter=40960; end
counter=40960+mod(counter-40960+1,8192);
packet=ev3V2SensorPacket(ports,types,counter);
if verbose
    fprintf('TX expected counter %d (0x%04X): %s\n',counter,counter,hexBytes(packet));
end
t=tic;
io.write(packet);
maxReads=3;
lastDiag='No reply';
for attempt=1:maxReads
    try
        raw=io.read();
    catch ME
        error('EV3:V2Reply','USB read failed (expected counter %d). Last reply: %s. %s',counter,lastDiag,ME.message);
    end
    b=wireBytes(raw);
    [reply,matched,unrelated,offset]=findFrame(b,counter);
    lastDiag=describe(raw,b,reply,offset);
    if verbose || ~matched
        fprintf('EV3 RX %d/%d, expected %d: %s\n',attempt,maxReads,counter,lastDiag);
    end
    if matched
        % Keep the original reply status, length, sensor type and value checks.
        v=ev3V2Decode(reply,counter,types);
        elapsed=toc(t);
        s=struct('distance',NaN,'reflectance',NaN);
        s.distance=v(types==30); if isempty(s.distance), s.distance=NaN; end
        s.reflectance=v(types==29); if isempty(s.reflectance), s.reflectance=NaN; end
        return
    end
    if ~unrelated
        error('EV3:V2Reply','Unrecognized USB reply; expected counter %d. %s',counter,lastDiag);
    end
    % Don't resend the command. The matching response may still be queued.
    % Only a well-formed unrelated response justifies another read.
    % This time check cannot interrupt a blocking low-level driver call.
    if toc(t)>=c.maxReadTime, break; end
end
error('EV3:V2Reply','No matching EV3 reply for counter %d (0x%04X). Last: %s',counter,counter,lastDiag);
end

function b=wireBytes(raw)
assert(isnumeric(raw) || islogical(raw) || ischar(raw),'EV3:V2Reply','Unsupported USB read output type: %s.',class(raw));
x=double(raw(:).');
assert(isreal(x) && all(isfinite(x)) && all(x==fix(x)) && all(x>=-128 & x<=255), ...
    'EV3:V2Reply','USB response contains non-byte values.');
% uint8(int8(-96)) would saturate to 0; modulo preserves 0xA0.
b=uint8(mod(x,256));
end

function [frame,matched,unrelated,offset]=findFrame(b,counter)
frame=b; matched=false; unrelated=false; offset=0;
% Test ordinary EV3 packet, then a single leading zero report-ID byte.
offsets=0;
if numel(b)>=6 && b(1)==0, offsets=[0 1]; end
for k=offsets
    q=b(k+1:end);
    if numel(q)<5, continue; end
    n=double(q(1))+256*double(q(2));
    id=double(q(3))+256*double(q(4));
    if n<3 || n+2>numel(q) || ~ismember(q(5),uint8([2 3 4 5]))
        continue
    end
    q=q(1:n+2);
    if id==counter
        frame=q; offset=k; matched=true; unrelated=false; return
    end
    if ~unrelated
        frame=q; offset=k; unrelated=true;
    end
end
end

function str=describe(raw,b,frame,offset)
if numel(frame)>=5
    rx=double(frame(3))+256*double(frame(4));
    n=double(frame(1))+256*double(frame(2));
    str=sprintf('got %d (0x%04X), len=%d, type=0x%02X, offset=%d, class=%s, bytes=%d, raw=%s', ...
        rx,rx,n,frame(5),offset,class(raw),numel(b),hexBytes(b));
else
    str=sprintf('short/empty reply, class=%s, bytes=%d, raw=%s',class(raw),numel(b),hexBytes(b));
end
end

function str=hexBytes(b)
str=strtrim(sprintf('%02X ',b(1:min(32,numel(b)))));
if numel(b)>32, str=[str ' ...']; end
if isempty(str), str='(empty)'; end
end
