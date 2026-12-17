function packet = ev3V1Packet(mailbox, value, counter, includeNull)
% EV3 numeric mailbox packet, tested wire format of the combined controller.
if nargin < 3, counter = 1; end
if nargin < 4, includeNull = true; end
validateattributes(value,{'numeric'},{'real','finite','scalar'});
validateattributes(counter,{'numeric'},{'scalar','integer','>=',0,'<=',65535});
validateattributes(includeNull,{'numeric','logical'},{'scalar','binary'});
name = char(mailbox);
assert(isrow(name) && ~isempty(name) && numel(name)<=31 && all(name>=32 & name<=126), 'Invalid mailbox name.');
payload = typecast(single(value),'uint8');
assert(isfinite(single(value)), 'Value does not fit in EV3 Single.');
[~,~,endian] = computer;
if endian=='B', payload=fliplr(payload); end
body = [le16(counter), uint8([129 158 numel(name)+double(includeNull)]), uint8(name), uint8(0), uint8([4 0]), payload];
packet = [le16(numel(body)), body];
end
function b = le16(n)
b = uint8([mod(n,256), floor(n/256)]);
end
