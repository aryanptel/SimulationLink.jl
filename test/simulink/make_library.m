% Makes a model with library blocks, and the results of Simulink with which test_simulink.jl compares the importer:
%
%   matlab -batch make_library
%
% Each block has an output of the model, and library.csv has the values that Simulink gives. It needs the DSP System
% Toolbox for the Sample and Hold. Made with R2026a.
%
% The steps are short, because Simulink sees only at the next step that clamping stops the integral of a PID Controller.

model = 'library'; P = 1.2; I = 2;
load_system('simulink'); load_system('simulink_extras'); load_system('dspsigops');
new_system(model); load_system(model);
set_param(model, 'Solver', 'ode45', 'StopTime', '5', 'RelTol', '1e-9', 'AbsTol', '1e-10', 'MaxStep', '0.0001', ...
    'ReturnWorkspaceOutputs', 'on', 'SaveFormat', 'Structure', 'OutputOption', 'SpecifiedOutputTimes', ...
    'OutputTimes', '0.013:0.05:5', 'UnconnectedInputMsg', 'none', 'UnconnectedOutputMsg', 'none', 'Creator', 'Embody');

compare = 'simulink/Logic and Bit Operations/Compare To Constant'; zero = 'simulink/Logic and Bit Operations/Compare To Zero';
flip = 'simulink_extras/Flip Flops/S-R Flip-Flop'; hold_ = 'dspsigops/Sample and Hold';
pid = 'simulink/Continuous/PID Controller';
discrete = 'simulink/Discrete/Discrete PID Controller';
limits = {'LimitOutput', 'on', 'UpperSaturationLimit', '1.5', 'LowerSaturationLimit', '-1'};
% Name, type, inputs, settings. The input `#s` is the trigger.
rows = {
    'u', 'built-in/Sin', {}, {'Amplitude', '2', 'Frequency', '3', 'Bias', '0.3', 'SampleTime', '0'}
    'w', 'built-in/Sin', {}, {'Frequency', '2', 'Phase', '1', 'Bias', '0.4', 'SampleTime', '0'}
    'fast', 'built-in/Sin', {}, {'Frequency', '7.1', 'Phase', '0.5', 'SampleTime', '0'}
    'v', 'built-in/Mux', {'u', 'w'}, {'Inputs', '2'}
    'set', compare, {'fast'}, {'relop', '>', 'const', '0.6'}
    'clear', compare, {'u'}, {'relop', '>=', 'const', 'P'}
    'less', compare, {'v'}, {'relop', '<', 'const', '[0.5 -0.1]'}
    'less or equal', compare, {'v'}, {'relop', '<=', 'const', '0.5'}
    'equal', compare, {'set'}, {'relop', '==', 'const', '1', 'OutDataTypeStr', 'uint8'}
    'not equal', compare, {'set'}, {'relop', '~=', 'const', '1'}
    'above zero', zero, {'v'}, {'relop', '>'}
    'below zero', zero, {'fast'}, {'relop', '<='}
    'flip flop', flip, {'set', 'clear'}, {}
    'flip flop on', flip, {'clear', 'set'}, {'initial_condition', '1'}
    'hold rising', hold_, {'v', '#set'}, {'initCond', '0.5'}
    'hold falling', hold_, {'u', '#set'}, {'trig', 'Falling edge', 'initCond', '0'}
    'hold either', hold_, {'u', '#fast'}, {'trig', 'Either edge', 'initCond', 'P'}
    'switch', 'built-in/Switch', {'u', 'flip flop', 'w'}, {'Criteria', 'u2 >= Threshold', 'Threshold', '0'}
    'switch above', 'built-in/Switch', {'u', 'set', 'w'}, {'Criteria', 'u2 > Threshold', 'Threshold', '1'}
    'delay', 'built-in/UnitDelay', {'set'}, {'SampleTime', '0.1'}
    'switch delay', 'built-in/Switch', {'u', 'delay', 'w'}, {'Criteria', 'u2 >= Threshold', 'Threshold', '-1'}
    'number', 'built-in/DataTypeConversion', {'set'}, {'OutDataTypeStr', 'double'}
    'switch number', 'built-in/Switch', {'u', 'number', 'w'}, {'Criteria', 'u2 >= Threshold', 'Threshold', '0'}
    'pid plain', pid, {'u'}, {'P', 'P', 'I', 'I', 'D', '0.3', 'N', '20'}
    'pid back', pid, {'u'}, [{'P', '1', 'I', '2', 'D', '0.1', 'N', '20', 'AntiWindupMode', 'back-calculation', 'Kb', '3'}, limits]
    'pid no windup', pid, {'u'}, [{'P', '1', 'I', '2', 'AntiWindupMode', 'none'}, limits]
    'pid clamping', pid, {'u'}, [{'P', '1', 'I', '2', 'AntiWindupMode', 'clamping'}, limits]
    'pi', pid, {'u'}, {'Controller', 'PI', 'P', '0.5', 'I', 'I'}
    'i only', pid, {'u'}, {'Controller', 'I', 'I', 'I'}
    'p only', pid, {'u'}, [{'Controller', 'P', 'P', 'P'}, limits]
    'pd', pid, {'u'}, {'Controller', 'PD', 'P', 'P', 'D', '0.3', 'N', '20'}
    'ideal', pid, {'u'}, {'Form', 'Ideal', 'P', 'P', 'I', 'I', 'D', '0.3', 'N', '20'}
    'initial', pid, {'u'}, {'P', 'P', 'I', 'I', 'D', '0.3', 'N', '20', 'InitialConditionForIntegrator', '0.7', 'InitialConditionForFilter', '-0.2'}
    'reset rising', pid, {'u', 'set'}, [{'P', 'P', 'I', 'I', 'D', '0.3', 'N', '20', 'ExternalReset', 'rising', ...
        'InitialConditionForIntegrator', '0.4', 'AntiWindupMode', 'back-calculation'}, limits]
    'reset falling', pid, {'u', 'set'}, [{'Controller', 'PI', 'P', '1', 'I', '2', 'ExternalReset', 'falling', 'AntiWindupMode', 'clamping'}, limits]
    'external', pid, {'u', 'set', 'w'}, [{'Controller', 'PI', 'P', 'P', 'I', 'I', 'ExternalReset', 'rising', ...
        'InitialConditionSource', 'external', 'AntiWindupMode', 'back-calculation'}, limits]
    'external both', pid, {'u', 'fast', 'w', 'u'}, [{'P', '1', 'I', '2', 'D', '0.1', 'N', '20', 'ExternalReset', 'either', ...
        'InitialConditionSource', 'external', 'AntiWindupMode', 'clamping'}, limits]
    'external start', pid, {'u', 'w'}, {'Controller', 'PI', 'P', '1', 'I', '2', 'InitialConditionSource', 'external'}
    'external pd', pid, {'u', 'set', 'w'}, {'Controller', 'PD', 'P', '1', 'D', '0.3', 'N', '20', 'ExternalReset', 'falling', 'InitialConditionSource', 'external'}
    'integrator', 'built-in/Integrator', {'v', 'v'}, {'InitialConditionSource', 'external'}
    'integrator reset', 'built-in/Integrator', {'u', 'fast', 'w'}, {'InitialConditionSource', 'external', 'ExternalReset', 'rising', ...
        'LimitOutput', 'on', 'UpperSaturationLimit', '1', 'LowerSaturationLimit', '-0.2'}
    'sampled', 'built-in/ZeroOrderHold', {'u'}, {'SampleTime', '0.1'}
    'sampled set', 'built-in/ZeroOrderHold', {'fast'}, {'SampleTime', '0.1'}
    'sampled pi', discrete, {'sampled'}, {'Controller', 'PI', 'P', 'P', 'I', 'I'}
    'sampled pid', discrete, {'sampled'}, [{'P', '1', 'I', '2', 'D', '0.1', 'N', '20', 'FilterMethod', 'Backward Euler', ...
        'AntiWindupMode', 'back-calculation', 'Kb', '3', 'SampleTime', '0.1'}, limits]
    'sampled clamping', discrete, {'sampled'}, [{'Controller', 'PI', 'P', '1', 'I', '2', 'AntiWindupMode', 'clamping'}, limits]
    'sampled reset', discrete, {'sampled', 'sampled set', 'sampled'}, [{'Controller', 'PI', 'P', '1', 'I', '2', 'ExternalReset', 'rising', ...
        'InitialConditionSource', 'external', 'AntiWindupMode', 'back-calculation', 'Kb', '3'}, limits]
    };

outputs = 0; names = {};
for k = 1:size(rows, 1)
    x = 40 + 200 * mod(k, 6); y = 40 + 110 * floor(k / 6);
    add_block(rows{k, 2}, [model '/' rows{k, 1}], rows{k, 4}{:}, 'Position', [x y x+60 y+60]);
end
for k = 1:size(rows, 1)
    for i = 1:numel(rows{k, 3})
        from = rows{k, 3}{i};
        if from(1) == '#', add_line(model, [from(2:end) '/1'], [rows{k, 1} '/Trigger']);
        else, add_line(model, [from '/1'], sprintf('%s/%d', rows{k, 1}, i)); end
    end
end
for k = 1:size(rows, 1)
    ports = get_param([model '/' rows{k, 1}], 'Ports');
    for i = 1:ports(2)
        outputs = outputs + 1; names{end + 1} = sprintf('y%d', outputs);
        add_block('built-in/Outport', [model '/' names{end}], 'Position', [1700 30*outputs 1730 30*outputs+14]);
        add_line(model, sprintf('%s/%d', rows{k, 1}, i), [names{end} '/1']);
    end
end

data = sim(model);
t = data.get('tout'); signals = data.get('yout'); signals = signals.signals;
file = fopen('library.csv', 'w'); fprintf(file, 'time'); y = [];
for k = 1:outputs
    for i = 1:size(signals(k).values, 2), fprintf(file, ',%s[%d]', names{k}, i); end
    y = [y double(signals(k).values)];
end
fprintf(file, '\n');
for r = 1:numel(t), fprintf(file, '%.10g', t(r)); fprintf(file, ',%.7g', y(r, :)); fprintf(file, '\n'); end
fclose(file);
save_system(model, 'library.slx'); close_system(model, 0);

% Leave out what the importer does not read, such as a picture and the name of the user.
folder = tempname; files = unzip('library.slx', folder);
keep = files(contains(files, [filesep 'simulink' filesep]) & endsWith(files, '.xml') & ...
    ~contains(files, {'stateflow', 'plugins', 'windowsInfo', 'graphicalInterface', 'modelDictionary'}));
zip('part.zip', strrep(keep, [folder filesep], ''), folder); movefile('part.zip', 'library.slx'); rmdir(folder, 's');
if isfolder('slprj'), rmdir('slprj', 's'); end
delete('*.slxc');
