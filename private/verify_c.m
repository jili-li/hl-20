function verification = verify_c(model, cases, runFolder, options)
%VERIFY_C Run normal and top-model SIL simulations with identical inputs.
comparisons = cell(numel(cases), 1);
modelCoverage = [];
codeCoverage = [];
if options.Coverage
    codeSettings = get_param(model, 'CodeCoverageSettings');
    codeSettings.TopModelCoverage = 'on';
end

for k = 1:numel(cases)
    testCase = cases(k);
    fprintf('Normal and SIL: %s\n', string(testCase.Name));
    input = case_simulation_input(model, testCase);
    if options.Coverage
        input = input.setModelParameter('CovEnable', 'on', ...
            'CovMetricStructuralLevel', 'MCDC', 'CovSaveSingleToWorkspaceVar', 'on', ...
            'CovSaveName', 'verificationCoverage');
    elseif ~isempty(which('cvtest'))
        input = input.setModelParameter('CovEnable', 'off');
    end

    normal = sim(input.setModelParameter('SimulationMode', 'normal'));
    silInput = input.setModelParameter('SimulationMode', 'software-in-the-loop');
    if options.Coverage
        silInput = silInput.setModelParameter('CodeCoverageSettings', codeSettings);
    end
    sil = sim(silInput);
    reference = normal.verificationOutputs;
    generated = sil.verificationOutputs;
    comparisons{k} = compare_simulink_outputs(reference, generated, ...
        options.AbsTol, options.RelTol);
    comparisons{k} = addvars(comparisons{k}, ...
        repmat(string(testCase.Name), height(comparisons{k}), 1), ...
        'Before', 1, 'NewVariableNames', 'Case');
    save(fullfile(runFolder, sprintf('case_%03d.mat', k)), ...
        'testCase', 'reference', 'generated');

    if options.Coverage
        modelCoverage = merge_coverage(modelCoverage, normal.verificationCoverage);
        codeCoverage = merge_coverage(codeCoverage, sil.verificationCoverage);
    end
end

verification.Comparisons = vertcat(comparisons{:});
writetable(verification.Comparisons, fullfile(runFolder, 'equivalence.csv'));
if options.Coverage
    verification.ModelCoverage = write_coverage(modelCoverage, model, ...
        fullfile(runFolder, 'model_coverage.html'));
    verification.CodeCoverage = write_coverage(codeCoverage, model + ".c", ...
        fullfile(runFolder, 'code_coverage.html'));
end
end

function total = merge_coverage(total, next)
assert(~isempty(next), 'simulink_to_c:MissingCoverage', ...
    'Coverage was requested but the simulation returned no data.');
if isempty(total)
    total = next;
else
    total = total + next;
end
end

function summary = write_coverage(data, target, filename)
cvhtml(char(filename), data, '-sRT=0');
summary = struct('Report', filename, ...
    'Execution', executioninfo(data, char(target)), ...
    'Decision', decisioninfo(data, char(target)), ...
    'Condition', conditioninfo(data, char(target)), ...
    'MCDC', mcdcinfo(data, char(target)));
end
