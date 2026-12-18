function testEV3V3Offline
% MOCK ONLY: never connects to EV3. Verify both readers, commands and config.
io=EV3V3MockIO();
v=ev3V3ArmIO(io,'monitor');
assert(isequal(v.angle,[-42 123])&&all(v.valid)&&isequal(v.motorType,[7 8]));
p=io.LastPacket;
assert(isequal(p(5:end),uint8([0 12 0 153 5 0 17 96 97 153 29 0 17 0 0 1 98 ...
    153 5 0 18 102 103 153 29 0 18 0 0 1 104])));
assert(ev3V3ArmIO(io,'read','B')==-42);
assert(ev3V3ArmIO(io,'read','C')==123);
io.SignedBytes=true;io.ReportPrefix=true;
v=ev3V3ArmIO(io,'monitor');assert(isequal(v.angle,[-42 123])&&all(v.valid));
io.SignedBytes=false;io.ReportPrefix=false;
io.TypeB=126;v=ev3V3ArmIO(io,'monitor');
assert(~v.valid(1)&&isnan(v.angle(1))&&v.valid(2)&&v.angle(2)==123);
io.TypeB=7;io.CountC=NaN;v=ev3V3ArmIO(io,'monitor');
assert(v.valid(1)&&~v.valid(2)&&isnan(v.angle(2)));io.CountC=123;
v=ev3V3ArmIO(io,'monitor-output');assert(isequal(v.angle,[-42 123])&&all(v.valid));
p=io.LastPacket;
assert(isequal(p(5:end),uint8([0 10 0 168 0 1 100 96 168 0 2 105 101])));
ev3V3ArmIO(io,'jog','B',-15);
p=io.LastPacket;assert(isequal(p(5:end),uint8([128 0 0 173 0 2 49 0 129 120 0 1])));
ev3V3ArmIO(io,'jog','C',15,200);
p=io.LastPacket;assert(isequal(p(5:end),uint8([128 0 0 173 0 4 15 0 130 200 0 0 1])));
ev3V3ArmIO(io,'stop','BC');
p=io.LastPacket;assert(isequal(p(5:end),uint8([128 0 0 163 0 6 1])));
io.WrongCounter=true;throws(@()ev3V3ArmIO(io,'monitor'));
io.WrongCounter=false;io.RejectNext=true;throws(@()ev3V3ArmIO(io,'monitor'));
throws(@()ev3V3ArmIO(io,'jog','A',15));throws(@()ev3V3ArmIO(io,'jog','B',15,251));
throws(@()EV3V3Configure(57,-83)); % wrong direction must be rejected
folder=tempname;mkdir(folder);
cleanup=onCleanup(@()rmdir(folder,'s')); %#ok<NASGU>
% Synthetic angles for archive test ONLY, not recommended real values.
file=EV3V3Configure(-57,83,[],fullfile(folder,'mock.ev3'));
assert(exist(file,'file')==2);sub=fullfile(folder,'unzipped');mkdir(sub);unzip(file,sub);
s=fileread(fullfile(sub,'V3Setup.ev3p'));
assert(hasValue(s,'v3_enable',1)&&hasValue(s,'v3_deployB',-57)&&hasValue(s,'v3_deployC',83));
assert(exist(fullfile(sub,'USB_V3_Single.ev3p'),'file')==2&&exist(fullfile(sub,'USB_V3_Both.ev3p'),'file')==2);
fprintf('V3 offline packet and project assertions passed. Hardware tests still required.\n');
end

function throws(f)
caught=false;try,f();catch,caught=true;end
assert(caught,'Expected rejection.');
end
function tf=hasValue(s,name,v)
pat=['ConfiguredValue="' name '"[\s\S]*?</ConfigurableMethodTerminal>\s*<ConfigurableMethodTerminal ConfiguredValue="' num2str(v) '"'];
tf=~isempty(regexp(s,pat,'once'));
end
