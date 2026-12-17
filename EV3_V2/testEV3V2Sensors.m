function testEV3V2Sensors(io,which,c)
% Stationary diagnostics; run with robot physically supported.
if nargin<2, which='both'; end
if nargin<3, c=ev3V2Config(); end
ev3V1Send(io,0,0,c.includeNull);
fprintf('Sensor test: %s. No motion references will be sent.\n',which);
for k=1:20
    [s,t]=ev3V2Read(io,c,which);
    fprintf('%2d: distance=%7.2f cm  reflection=%6.1f %%  USB read=%6.1f ms\n',k,s.distance,s.reflectance,1000*t);
    pause(0.15);
end
end
