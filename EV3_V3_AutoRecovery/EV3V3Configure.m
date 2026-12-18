function out = EV3V3Configure(frontTravel,rearTravel,settings,out)
% Generate a NEW calibrated EV3-G project. No USB communication.
% frontTravel = B deployed minus B stowed encoder count (signed motor degrees).
% rearTravel  = C deployed minus C stowed encoder count (signed motor degrees).
% Positive gyro angle is forward. Measure, never guess arm travel.
validateattributes(frontTravel,{'numeric'},{'scalar','finite','real','integer'});
validateattributes(rearTravel,{'numeric'},{'scalar','finite','real','integer'});
assert(frontTravel<=-10 && frontTravel>=-360 && rearTravel>=10 && rearTravel<=360, ...
    'Confirmed directions: B must be -10..-360 degrees and C +10..+360 degrees.');
if nargin<3 || isempty(settings), settings=struct(); end
defaults=struct('trigger',15,'deployPower',30,'retractPower',18,'timeout',4);
fn=fieldnames(defaults);
for i=1:numel(fn)
    if ~isfield(settings,fn{i}), settings.(fn{i})=defaults.(fn{i}); end
    validateattributes(settings.(fn{i}),{'numeric'},{'scalar','real','finite'});
end
assert(settings.trigger>=8 && settings.trigger<=35,'Tilt threshold must be 8..35 degrees.');
assert(settings.deployPower>=10 && settings.deployPower<=45,'Deploy power must be 10..45.');
assert(settings.retractPower>=10 && settings.retractPower<=30,'Retract power must be 10..30.');
assert(settings.timeout>=2 && settings.timeout<=6,'Timeout must be 2..6 seconds.');
base=fileparts(mfilename('fullpath'));
if nargin<4 || isempty(out), out=fullfile(base,'EV3_V3_Calibrated.ev3'); end
out=char(out);
[~,~,ext]=fileparts(out);
assert(strcmpi(ext,'.ev3'),'Output must have .ev3 extension.');
template=fullfile(base,'EV3_V3_Template.ev3');
assert(~strcmpi(out,template),'Never overwrite the uncalibrated template.');
assert(exist(template,'file')==2,'EV3_V3_Template.ev3 is missing.');
tmp=tempname; mkdir(tmp);
z=[tempname '.zip'];
cleanup=onCleanup(@()tidy(tmp,z)); %#ok<NASGU>
unzip(template,tmp);
path=fullfile(tmp,'V3Setup.ev3p');
s=fileread(path);
names={'v3_enable','v3_deployB','v3_deployC','v3_trigger','v3_deployPower','v3_retractPower','v3_timeout'};
values=[1 frontTravel rearTravel settings.trigger settings.deployPower settings.retractPower settings.timeout];
for i=1:numel(names)
    % Match the unique name field and then the adjacent numeric value field.
    marker=['ConfiguredValue="' names{i} '"'];
    at=strfind(s,marker);
    assert(isscalar(at),'Unexpected configuration layout for %s.',names{i});
    tail=at+length(marker);
    [a,b]=regexp(s(tail:end),'ConfiguredValue="[-+0-9.eE]+"','start','end','once');
    assert(~isempty(a) && a<500,'Missing numeric value for %s.',names{i});
    a=tail+a-1; b=tail+b-1;
    assert(~isempty(regexp(s(b+1:min(b+200,end)),'^\s*>\s*<Terminal Id="valueIn"','once')), ...
        'Did not find the valueIn terminal for %s.',names{i});
    s=[s(1:a-1) sprintf('ConfiguredValue="%.8g"',values(i)) s(b+1:end)];
end
fid=fopen(path,'w'); assert(fid>=0,'Cannot update V3 setup file.');
fwrite(fid,s,'char'); fclose(fid);
% Original EV3 projects have their files flat at the archive root.
items=dir(tmp); items=items(~[items.isdir]); files={items.name};
assert(any(strcmp(files,'Project.lvprojx')) && any(strcmp(files,'USB_V3_Single.ev3p')));
zip(z,files,tmp);
[ok,msg]=movefile(z,out,'f'); assert(ok,msg);
fprintf('Created calibrated project: %s\n',out);
fprintf('B signed travel: %+g deg; C signed travel: %+g deg.\n',frontTravel,rearTravel);
end

function tidy(tmp,z)
if exist(tmp,'dir'), rmdir(tmp,'s'); end
if exist(z,'file'), delete(z); end
end
