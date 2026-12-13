function modelFile = build_hl20_model(outputFolder, sampledBoundary)
%BUILD_HL20_MODEL Add a flat C-facing interface around the original block.
model = 'hl20_ground_reaction';
if ~isfolder(outputFolder)
    mkdir(outputFolder);
end
[~, info] = fileattrib(outputFolder);
modelFolder = tempname(info.Name);
mkdir(modelFolder);
modelFile = fullfile(modelFolder, [model '.slx']);

load_system('asbhl20vehicle');
load_system('asbhl20');
source = find_system('asbhl20vehicle', 'LookUnderMasks', 'all', ...
    'MatchFilter', @Simulink.match.allVariants, ...
    'RegExp', 'on', 'Name', '^LandingGear.GroundReaction$');
assert(isscalar(source), 'hl20:SourceSubsystem', ...
    'Expected a single LandingGear GroundReaction block in asbhl20vehicle.');

assert(~bdIsLoaded(model), 'hl20:HarnessNameConflict', ...
    'Close %s before running the example.', model);
new_system(model);
closeModel = onCleanup(@() close_system(model, 0));
set_param(model, 'DataDictionary', get_param('asbhl20', 'DataDictionary'), ...
    'SolverType', 'Fixed-step', 'Solver', get_param('asbhl20', 'Solver'), ...
    'FixedStep', get_param('asbhl20', 'FixedStep'), 'StartTime', '0');
% Keep adaptations local to the generated harness.
add_block(source{1}, [model '/GroundReaction'], 'CopyOption', 'nolink', ...
    'Position', [610 140 755 310]);

plantStep = get_param('asbhl20', 'FixedStep');
if sampledBoundary
    set_param([model '/GroundReaction/EnvData'], 'SampleTime', plantStep);
end
inputs = {
    'hground',       'double',  '1',     plantStep;
    'GearDownCmd',   'boolean', '1',     plantStep;
    'brake',         'double',  '1',     plantStep;
    'alt_m',         'double',  '1',     plantStep;
    'phi_theta_psi', 'double',  '3',     plantStep;
    'DCM',           'double',  '[3 3]', plantStep;
    'Ve',            'double',  '3',     plantStep;
    'pqr',           'double',  '3', plantStep
};
if ~sampledBoundary
    inputs(:,4) = {'Ts'; 'Ts'; 'Ts'; '0'; '0'; '0'; '0'; '0'};
end
for k = 1:size(inputs, 1)
    y = 60 + 40*k;
    add_block('built-in/Inport', [model '/' inputs{k, 1}], ...
        'Port', num2str(k), 'OutDataTypeStr', inputs{k, 2}, ...
        'PortDimensions', inputs{k, 3}, 'SampleTime', inputs{k, 4}, ...
        'Interpolate', 'off', 'Position', [45 y 75 y+14]);
end

add_bus(model, 'EnvData', "hground", 120);
add_bus(model, 'cmd', ["GearDownCmd", "brake"], 210);
add_bus(model, 'PosLLA', "alt_m", 300);
add_bus(model, 'plant', ["PosLLA", "phi_theta_psi", "DCM", "Ve", "pqr"], 370);
add_line(model, 'EnvData/1', 'GroundReaction/1', 'autorouting', 'on');
add_line(model, 'cmd/1', 'GroundReaction/2', 'autorouting', 'on');
add_line(model, 'plant/1', 'GroundReaction/3', 'autorouting', 'on');

signals = ["WOW", "GearCmprs", "WheelSpeed", "GearPos"];
add_block('built-in/BusSelector', [model '/LGData'], ...
    'OutputSignals', char(join(signals, ',')), 'Position', [825 200 830 345]);
add_line(model, 'GroundReaction/2', 'LGData/1');
outputNames = ["FM", signals];
for k = 1:numel(outputNames)
    name = outputNames(k);
    y = 145 + 40*k;
    add_block('built-in/Outport', model + "/" + name, ...
        'Port', num2str(k), 'Position', [960 y 990 y+14]);
    sourcePort = "GroundReaction/1";
    if k > 1
        sourcePort = "LGData/" + (k-1);
    end
    if sampledBoundary
        % Discrete component outputs are required by top-model SIL.
        holdName = char("Sample_" + name);
        add_block('built-in/ZeroOrderHold', [model '/' holdName], ...
            'SampleTime', plantStep, 'Position', [880 y-4 910 y+18]);
        add_line(model, char(sourcePort), [holdName '/1'], 'autorouting', 'on');
        sourcePort = string(holdName) + "/1";
    end
    add_line(model, char(sourcePort), char(name + "/1"), 'autorouting', 'on');
end
save_system(model, modelFile);
end

function add_bus(model, name, fields, y)
block = [model '/' name];
if strcmp(name, 'plant'), x = 460; else, x = 245; end
add_block('built-in/BusCreator', block, 'Inputs', num2str(numel(fields)), ...
    'Position', [x y x+8 y+20*numel(fields)]);
for k = 1:numel(fields)
    line = add_line(model, char(fields(k) + "/1"), [name '/' num2str(k)], ...
        'autorouting', 'on');
    set_param(line, 'Name', char(fields(k)));
end
end
