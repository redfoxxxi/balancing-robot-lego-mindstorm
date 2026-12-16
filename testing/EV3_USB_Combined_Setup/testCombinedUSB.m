function testCombinedUSB(io, includeNull)
% Interactive movement test: inspect each movement before proceeding.
if nargin < 2, includeNull = true; end
commands = [0 0; 10 0; -10 0; 0 10; 0 -10; 10 5; 10 -5; 0 0];
labels = {'Stationary','Forward','Backward','Positive steering','Negative steering','Forward + positive steering','Forward + negative steering','Stationary'};
for k = 1:size(commands,1)
    fprintf('\n%d: %s (%g,%g)\n',k,labels{k},commands(k,1),commands(k,2));
    s = input('Confirm brick is stationary and ready: Enter to test, q to quit: ','s');
    if ~isempty(s), return; end
    ev3DriveCombinedUSB(io, commands(k,1), commands(k,2), includeNull);
end
end
