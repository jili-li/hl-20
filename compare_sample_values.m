function result = compare_sample_values(time, reference, actualTime, actual, absTol, relTol)
%COMPARE_SAMPLE_VALUES Compare corresponding samples without interpolation.
% Discrete values are exact. Finite floating-point values use mixed tolerance.
if isempty(time) || ~isequal(time, actualTime)
    error('simulink_to_c:SampleGrid', 'The output time grids must match and be nonempty.');
end
if ~isequal(size(reference), size(actual)) || ~strcmp(class(reference), class(actual))
    error('simulink_to_c:SignalShape', 'Output dimensions or data types differ.');
end
if isempty(reference)
    error('simulink_to_c:EmptyOutput', 'The logged output has no values.');
end

if isfloat(reference)
    expected = double(reference);
    observed = double(actual);
    errorMagnitude = abs(observed - expected);
    finite = ~isnan(expected) & ~isinf(expected) & ...
        ~isnan(observed) & ~isinf(observed);
    passed = finite & isfinite_error(errorMagnitude) & ...
        errorMagnitude <= absTol + relTol .* abs(expected);
    errorMagnitude(~passed & ~isfinite_error(errorMagnitude)) = Inf;
    maxAbsError = max(errorMagnitude(:));
else
    passed = reference == actual;
    % Preserve exact integer comparisons even beyond double's exact range.
    maxAbsError = NaN;
end
result = struct('Passed', all(passed(:)), 'Samples', numel(time), ...
    'FailedValues', nnz(~passed), 'MaxAbsError', maxAbsError);
end

function finite = isfinite_error(value)
finite = ~isnan(value) & ~isinf(value);
end
