function [ready,reason] = ev3V2SensorStatus(mode,s,c)
% Check availability only. A no-echo or invalid sample is a WAIT, not a stop.
% Correct sensor types and protocol framing are checked by ev3V2Read/Decode.
mode=lower(char(mode));
needSonar=any(strcmp(mode,{'obstacle','obstacle-proportional','follow','follow-proportional'})) || ...
    (strcmp(mode,'line') && c.lineGuard);
ready=false;
if needSonar && (~isfinite(s.distance) || s.distance<0 || s.distance>=254.9)
    reason='No valid ultrasonic echo - waiting'; return
end
if strcmp(mode,'line') && (~isfinite(s.reflectance) || s.reflectance<0 || s.reflectance>100)
    reason='Invalid reflectance - waiting'; return
end
ready=true; reason='';
end
