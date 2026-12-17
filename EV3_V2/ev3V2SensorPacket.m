function [packet,expected] = ev3V2SensorPacket(ports,types,counter)
% Query GET_TYPEMODE followed by READY_SI (mode 0) per input.
% GET_TYPEMODE stores 2 bytes; READY_SI stores a 4-byte IEEE754 Single.
% Input 2 is reserved for gyro: refuse to address it.
validateattributes(ports,{'numeric'},{'vector','integer','>=',1,'<=',4});
assert(all(ports~=2) && numel(unique(ports))==numel(ports),'Invalid or duplicate sensor port; port 2 is gyro.');
assert(numel(ports)==numel(types) && all(ismember(types,[29 30])), 'Expected native EV3 sensor types 29/30.');
validateattributes(counter,{'numeric'},{'scalar','integer','>=',0,'<=',65535});
ops=uint8([]);
for k=1:numel(ports)
    g=6*(k-1);
    p=ports(k)-1;
    % Type 0 means no change of sensor type. Mode 0 = reflected / cm.
    ops=[ops uint8([153 5 0 p 96+g 97+g 153 29 0 p 0 0 1 98+g])]; %#ok<AGROW>
end
expected=6*numel(ports);
body=[uint8([mod(counter,256) floor(counter/256) 0 expected 0]) ops];
packet=[uint8([mod(numel(body),256) floor(numel(body)/256)]) body];
end
