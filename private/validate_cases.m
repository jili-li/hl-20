function validate_cases(model, cases)
%VALIDATE_CASES Validate metadata and require an observable model interface.
if isempty(cases)
    return
end
assert(all(isfield(cases, {'Name', 'StopTime', 'Inputs'})), ...
    'simulink_to_c:CaseFields', 'Each case requires Name, StopTime and Inputs.');
inports = find_system(model, 'SearchDepth', 1, 'BlockType', 'Inport');
% Several In Bus Element blocks can represent the same root port.
portCount = numel(unique(cellfun(@(block) get_param(block, 'Port'), ...
    inports, 'UniformOutput', false)));
outports = find_system(model, 'SearchDepth', 1, 'BlockType', 'Outport');
assert(~isempty(outports), 'simulink_to_c:NoOutputs', ...
    'Verification requires observable root output ports.');
names = strings(size(cases));
for k = 1:numel(cases)
    testCase = cases(k);
    names(k) = string(testCase.Name);
    assert(~ismissing(names(k)) && strlength(strtrim(names(k))) > 0, ...
        'simulink_to_c:CaseName', 'Each case needs a nonempty name.');
    validateattributes(testCase.StopTime, {'double'}, ...
        {'scalar', 'real', 'finite', 'nonnegative'}, mfilename, 'StopTime');
    assert(isa(testCase.Inputs, 'Simulink.SimulationData.Dataset') && ...
        numElements(testCase.Inputs) == portCount, ...
        'simulink_to_c:CaseInputs', ...
        'Case %s requires one Dataset element per root input port.', names(k));
end
assert(numel(unique(names)) == numel(names), 'simulink_to_c:CaseName', ...
    'Case names must be unique.');
end
