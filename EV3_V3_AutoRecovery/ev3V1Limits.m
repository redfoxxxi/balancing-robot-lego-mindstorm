function limits=ev3V1Limits()
% Experimental high-speed command envelope for USB_HS_Continuous.
% Keep this cap matched with the brick Speed Listener.
% Reference units are NOT motor power, RPM, or measured cm/s.
limits.maxSpeed=150;
limits.maxSteer=30;
limits.defaultSpeed=10;
end
