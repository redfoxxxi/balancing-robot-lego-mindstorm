function ev3DriveCombinedUSB(io, speed, steering, includeNull)
% Run USB_Combined_Test on the brick before calling this function.
% Each call sends two raw numeric mailboxes, then waits for the 1 s pulse.
% Use your existing working USB object; no second connection is opened.
if nargin < 4, includeNull = true; end
validateattributes(speed, {'numeric'}, {'real','finite','scalar','>=',-50,'<=',50});
validateattributes(steering, {'numeric'}, {'real','finite','scalar','>=',-30,'<=',30});
validateattributes(includeNull, {'numeric','logical'}, {'scalar','binary'});
sendNumber(io, 'DRV_SPEED', speed, includeNull);
pause(0.5); % allow the brick to display speed and enter its steering wait
sendNumber(io, 'DRV_STEER', steering, includeNull);
fprintf('Requested speed=%g, steering=%g. Check both values on brick.', speed, steering);
pause(1.5); % allow the onboard 1 s movement pulse to end before another call
end

function sendNumber(io, mailbox, value, includeNull)
persistent counter
if isempty(counter), counter = 0; end
counter = mod(counter+1, 65536);
name = uint8(mailbox);
payload = typecast(single(value), 'uint8');
[~,~,endian] = computer;
if endian == 'B', payload = fliplr(payload); end
body = [le16(counter), uint8([129 158 numel(name)+double(includeNull)]), name, uint8(0), uint8([4 0]), payload];
io.write([le16(numel(body)), body]);
end

function b = le16(n)
b = uint8([mod(n,256),floor(n/256)]);
end
