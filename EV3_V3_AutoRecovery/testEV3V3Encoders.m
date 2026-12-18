function testEV3V3Encoders(io)
% STOP brick programs and close all GUIs first. Read only; no motor commands.
fprintf('Testing B/C encoder monitoring (no motion).\n');
for methods={'monitor','monitor-output'}
    try
        v=ev3V3ArmIO(io,methods{1});
        fprintf('%s | B: %+g deg (type %g) | C: %+g deg (type %g) | %.1f ms | counter %d\n', ...
            v.method,v.angle(1),v.motorType(1),v.angle(2),v.motorType(2),1000*v.rtt,v.counter);
        fprintf('Valid flags: B=%d C=%d\n',v.valid(1),v.valid(2));
    catch ME
        fprintf(2,'%s: %s\n',methods{1},ME.message);
    end
end
end
