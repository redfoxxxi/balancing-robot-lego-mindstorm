function ev3V1Send(io, speed, steering, includeNull)
% One heartbeat: send BOTH movement references to USB_HS_Continuous.
% No motor opcodes, no second connection and no pulse-duration pause.
% Refresh at about 4 Hz; both axes expire independently after 0.8 s.
% A successful write is not a receipt acknowledgment. Do not mix with old API.
if nargin < 4, includeNull = true; end
limits=ev3V1Limits();
validateattributes(speed,{'numeric'},{'real','finite','scalar','>=',-limits.maxSpeed,'<=',limits.maxSpeed});
validateattributes(steering,{'numeric'},{'real','finite','scalar','>=',-limits.maxSteer,'<=',limits.maxSteer});
persistent counter
if isempty(counter), counter=0; end
counter=mod(counter+1,65536);
io.write(ev3V1Packet('V1_SPEED',speed,counter,includeNull));
counter=mod(counter+1,65536);
io.write(ev3V1Packet('V1_STEER',steering,counter,includeNull));
end
