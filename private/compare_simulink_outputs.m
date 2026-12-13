function report = compare_simulink_outputs(reference, actual, absTol, relTol)
%COMPARE_SIMULINK_OUTPUTS Compare every root port and every bus leaf.
count = numElements(reference);
assert(count > 0 && count == numElements(actual), ...
    'simulink_to_c:OutputCount', 'Normal and SIL output port counts differ or are zero.');
ports = cell(count, 1);
for k = 1:count
    expected = reference.getElement(k);
    observed = actual.getElement(k);
    assert(strcmp(expected.Name, observed.Name), 'simulink_to_c:OutputName', ...
        'Normal and SIL output names differ for port %d.', k);
    label = string(expected.Name);
    if strlength(label) == 0
        label = "Outport " + k;
    end
    ports{k} = compare_leaf(label, expected.Values, observed.Values, absTol, relTol);
end
report = vertcat(ports{:});
end

function report = compare_leaf(name, expected, observed, absTol, relTol)
if isa(expected, 'timeseries') && isa(observed, 'timeseries')
    result = compare_sample_values(expected.Time, expected.Data, ...
        observed.Time, observed.Data, absTol, relTol);
    report = addvars(struct2table(result), name, 'Before', 1, ...
        'NewVariableNames', 'Output');
elseif isstruct(expected) && isscalar(expected) && ...
        isstruct(observed) && isscalar(observed)
    fields = fieldnames(expected);
    assert(~isempty(fields) && isequal(fields, fieldnames(observed)), ...
        'simulink_to_c:BusFields', 'Output %s has different or empty bus fields.', name);
    parts = cell(size(fields));
    for k = 1:numel(fields)
        field = fields{k};
        parts{k} = compare_leaf(name + "." + field, expected.(field), ...
            observed.(field), absTol, relTol);
    end
    report = vertcat(parts{:});
else
    error('simulink_to_c:OutputFormat', ...
        'Output %s must contain fixed-size timeseries or a scalar bus of timeseries.', name);
end
end
