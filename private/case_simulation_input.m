function input = case_simulation_input(model, testCase)
%CASE_SIMULATION_INPUT Configure input replay and non-decimated root outputs.
input = Simulink.SimulationInput(model);
input = input.setModelParameter('StopTime', sprintf('%.17g', testCase.StopTime), ...
    'ReturnWorkspaceOutputs', 'on', 'SaveOutput', 'on', ...
    'OutputSaveName', 'verificationOutputs', 'SaveFormat', 'Dataset', ...
    'DatasetSignalFormat', 'timeseries', 'LimitDataPoints', 'off', ...
    'Decimation', '1');
if numElements(testCase.Inputs) > 0
    input = input.setExternalInput(testCase.Inputs);
else
    input = input.setModelParameter('LoadExternalInput', 'off');
end
end
