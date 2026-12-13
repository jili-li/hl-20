function result = run_hl20_reference(modelFile, cases)
%RUN_HL20_REFERENCE Run the original subsystem in normal Simulink mode.
[runFolder, model] = fileparts(modelFile);
load_system(modelFile);
closeModel = onCleanup(@() close_system(model, 0));
for k = 1:numel(cases)
    testCase = cases(k);
    input = case_simulation_input(model, testCase);
    normal = sim(input.setModelParameter('SimulationMode', 'normal'));
    reference = normal.verificationOutputs;
    save(fullfile(runFolder, sprintf('case_%03d.mat', k)), 'testCase', 'reference');
end
result = struct('ModelFile', string(modelFile), 'RunFolder', string(runFolder), ...
    'Verified', false);
end
