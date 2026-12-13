function suite = test_simulink_to_c
suite = functiontests(localfunctions);
end

function setupOnce(test)
test.applyFixture(matlab.unittest.fixtures.PathFixture(fileparts(fileparts(mfilename('fullpath')))));
folder = tempname;
mkdir(folder);
test.addTeardown(@() rmdir(folder, 's'));
model = 'conversion_smoke_test';
new_system(model);
closeModel = onCleanup(@() close_system(model, 0));
add_block('simulink/Sources/In1', [model '/u']);
add_block('simulink/Discontinuities/Saturation', [model '/Clamp'], ...
    'UpperLimit', '1', 'LowerLimit', '-1');
add_block('simulink/Sinks/Out1', [model '/y']);
add_line(model, 'u/1', 'Clamp/1');
add_line(model, 'Clamp/1', 'y/1');
set_param(model, 'Solver', 'FixedStepDiscrete', 'FixedStep', '0.1');
test.TestData.ModelFile = fullfile(folder, [model '.slx']);
test.TestData.BuildFolder = folder;
save_system(model, test.TestData.ModelFile);
end

function testCodeOnly(test)
result = simulink_to_c(test.TestData.ModelFile, test.TestData.BuildFolder);
verifyTrue(test, isfile(result.Source) && isfile(result.Header) && isfile(result.Package));
verifyFalse(test, result.Verified);
manifest = load(fullfile(result.RunFolder, 'result.mat'), 'result');
verifyEqual(test, manifest.result.Package, result.Package);
verifyFalse(test, manifest.result.Verified);
end

function testCodeEquivalenceAndCoverage(test)
input = Simulink.SimulationData.Dataset;
input = input.addElement(timeseries([-2;-1;0;1;2], (0:4)'*0.1), 'u');
scenario = struct('Name', "clamp boundaries", 'StopTime', 0.4, 'Inputs', input);
result = simulink_to_c(test.TestData.ModelFile, test.TestData.BuildFolder, Cases=scenario);
verifyTrue(test, result.Verified);
verifyEqual(test, result.Verification.Comparisons.Samples, 5);
verifyEqual(test, result.Verification.Comparisons.MaxAbsError, 0);
verifyTrue(test, isfile(result.Verification.ModelCoverage.Report));
verifyTrue(test, isfile(result.Verification.CodeCoverage.Report));
verifyTrue(test, isfile(result.Package));
end

function testRejectWrongInputCount(test)
scenario = struct('Name', "missing input", 'StopTime', 0.4, ...
    'Inputs', Simulink.SimulationData.Dataset);
verifyError(test, @() simulink_to_c(test.TestData.ModelFile, ...
    test.TestData.BuildFolder, Cases=scenario), 'simulink_to_c:CaseInputs');
end

function testSharedRootBusAndDeferredManifest(test)
model = 'conversion_shared_bus_test';
new_system(model);
closeModel = onCleanup(@() close_system(model, 0));
first = [model '/first'];
add_block('simulink/Ports & Subsystems/In Bus Element', first, ...
    'PortName', 'input_bus', 'Element', 'first');
add_block(first, [model '/second'], 'PortName', 'input_bus', 'Element', 'second');
add_block('simulink/Math Operations/Sum', [model '/Total']);
add_block('built-in/Outport', [model '/y']);
add_line(model, 'first/1', 'Total/1');
add_line(model, 'second/1', 'Total/2');
add_line(model, 'Total/1', 'y/1');
set_param(model, 'Solver', 'FixedStepDiscrete', 'FixedStep', '0.1');
modelFile = fullfile(test.TestData.BuildFolder, [model '.slx']);
save_system(model, modelFile);
clear closeModel

bus = struct('first', timeseries([1;2], [0;0.1]), ...
    'second', timeseries([3;4], [0;0.1]));
input = Simulink.SimulationData.Dataset;
input = input.addElement(bus, 'input_bus');
scenario = struct('Name', "one bus from two blocks", 'StopTime', 0.1, 'Inputs', input);
result = simulink_to_c(modelFile, test.TestData.BuildFolder, ...
    Cases=scenario, Coverage=false, PublishResult=false);
verifyTrue(test, result.Verified);
verifyTrue(test, isfile(result.Package));
verifyFalse(test, isfile(fullfile(result.RunFolder, 'result.mat')));
data = load(fullfile(result.RunFolder, 'case_001.mat'), 'generated');
signal = getElement(data.generated, 1);
verifyEqual(test, signal.Values.Data(:), [4;6]);
end
