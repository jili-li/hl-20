function [summary, responses] = check_hl20_scenarios(result, cases, checks)
%CHECK_HL20_SCENARIOS Require physical transitions and responses to input changes.
count = numel(cases);
summary = table('Size', [count 8], ...
    'VariableTypes', {'string','double','logical','logical','double', ...
    'double','double','double'}, ...
    'VariableNames', {'Case','ForceSamples','TouchesGround','HasAirborneSamples', ...
    'MaxAbsFM','GearPositionSpan','MixedContactSamples','MaxCompressionSpreadM'});
runs = cell(1, count);
for k = 1:count
    data = load(fullfile(result.RunFolder, sprintf('case_%03d.mat', k)), ...
        'testCase', 'reference');
    output = data.reference;
    for port = 1:numElements(output)
        signal = getElement(output, port);
        samples = signal.Values.Data;
        assert(~isempty(samples) && all(isfinite(samples(:))), ...
            'hl20:InvalidOutput', 'Case %d, port %d has invalid samples.', k, port);
    end
    [forces, time] = get_data(output, 'FM', 1);
    wow = get_data(output, 'WOW', 2);
    angle = get_data(output, 'GearPos', 5);
    compression = get_data(output, 'GearCmprs', 3);
    contact = any(wow, 2);
    mixedContact = nnz(contact & ~all(wow, 2));
    compressionSpread = max(max(compression, [], 2) - min(compression, [], 2));
    runs{k} = struct('Forces', forces, 'Time', time, 'Contact', contact);
    summary(k,:) = {string(data.testCase.Name), numel(time), any(wow(:)), ...
        any(~wow(:)), max(abs(forces(:))), max(angle(:))-min(angle(:)), ...
        mixedContact, compressionSpread};

    if k == checks.Airborne
        assert(~summary.TouchesGround(k) && summary.GearPositionSpan(k) > 1, ...
            'hl20:AirborneScenario', ...
            'The airborne case must move the gear without wheel contact.');
    else
        assert(summary.TouchesGround(k) && summary.HasAirborneSamples(k) && ...
            summary.MaxAbsFM(k) > 0, 'hl20:TouchdownScenario', ...
            'Case %d must exercise both wheel contact states and produce loads.', k);
    end
end
writetable(summary, fullfile(result.RunFolder, 'hl20_scenarios.csv'));
assert(summary.MixedContactSamples(checks.Banked) >= 5 && ...
    summary.MaxCompressionSpreadM(checks.Banked) > 1e-3, ...
    'hl20:AsymmetricContact', 'Banked touchdown must exercise asymmetric wheel loading.');

% The official model multiplies longitudinal and lateral tire forces by zero.
% Controlled cases check the resulting invariance with an active input change.
brake = check_response(runs, cases, checks.Brake, "Braking", "brake", 1, "Fx", 1);
slip = check_response(runs, cases, checks.Slip, "Lateral slip", "Ve", 2, "Fy", 2);
responses = [brake; slip];
writetable(responses, fullfile(result.RunFolder, 'hl20_responses.csv'));
assert(all(responses.Passed), 'hl20:ForceResponse', ...
    'The official zero-gain tire channels must leave the controlled outputs unchanged. See %s.', ...
    result.RunFolder);
end

function response = check_response(runs, cases, pair, label, input, inputColumn, component, outputColumn)
driven = runs{pair(1)};
control = runs{pair(2)};
assert(isequal(driven.Time, control.Time), 'hl20:ResponseTime', ...
    'The controlled comparison must use a shared time grid.');

drivenValues = input_data(cases(pair(1)).Inputs, input);
controlValues = input_data(cases(pair(2)).Inputs, input);
changed = drivenValues(:, inputColumn) ~= controlValues(:, inputColumn);
active = driven.Contact & control.Contact & changed;
assert(nnz(active) >= 5, 'hl20:NoResponseWindow', ...
    'Expected at least five shared contact samples with different %s input.', input);
delta = driven.Forces(:, outputColumn) - control.Forces(:, outputColumn);
passed = isequal(driven.Forces, control.Forces);
response = table(label, component, string(cases(pair(1)).Name), ...
    string(cases(pair(2)).Name), nnz(active), max(abs(delta(active))), passed, ...
    'VariableNames', {'Response','Component','Stimulus','Control','ChangedInputContactSamples', ...
    'MaxAbsDeltaN','Passed'});
end

function values = input_data(dataset, name)
signal = getElement(dataset, char(name));
if isa(signal, 'Simulink.SimulationData.Signal')
    signal = signal.Values;
end
values = signal.Data;
end

function [values, time] = get_data(dataset, name, port)
names = getElementNames(dataset);
if any(strcmp(names, name))
    signal = getElement(dataset, name);
else
    signal = getElement(dataset, port);
end
values = signal.Values.Data;
time = signal.Values.Time;
end
