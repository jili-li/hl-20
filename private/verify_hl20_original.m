function summary = verify_hl20_original(original, result, cases)
%VERIFY_HL20_ORIGINAL Compare C with Simulink using the unsampled I/O boundary.
casesCompared = cell(numel(cases), 1);
for k = 1:numel(cases)
    filename = sprintf('case_%03d.mat', k);
    originalData = load(fullfile(original.RunFolder, filename), 'reference');
    codeData = load(fullfile(result.RunFolder, filename), 'generated');
    % Scan interface values in port order. Signal labels may include virtual bus
    % annotations in the source model, while the sampled boundary has its own names.
    for port = 1:numElements(originalData.reference)
        source = originalData.reference.getElement(port);
        target = codeData.generated.getElement(port);
        source.Name = target.Name;
        originalData.reference = originalData.reference.setElement(port, source);
    end
    comparisons = compare_simulink_outputs(originalData.reference, codeData.generated, ...
        result.AbsTol, result.RelTol);
    casesCompared{k} = addvars(comparisons, ...
        repmat(string(cases(k).Name), height(comparisons), 1), ...
        'Before', 1, 'NewVariableNames', 'Case');
end
summary = vertcat(casesCompared{:});
writetable(summary, fullfile(result.RunFolder, 'original_equivalence.csv'));
assert(all(summary.Passed), 'hl20:OriginalMismatch', ...
    'Generated C differs from the original interface simulations. See %s.', result.RunFolder);
end
