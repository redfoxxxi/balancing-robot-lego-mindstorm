classdef EV3V1MockIO < handle
    % Offline test transport; no hardware.
    properties
        Packets = {}
    end
    methods
        function write(obj,packet)
            obj.Packets{end+1}=uint8(packet);
        end
    end
end
