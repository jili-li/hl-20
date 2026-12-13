function suite = test_compare_sample_values
suite = functiontests(localfunctions);
end

function setupOnce(test)
test.applyFixture(matlab.unittest.fixtures.PathFixture(fileparts(fileparts(mfilename('fullpath')))));
end

function testFloatingPointTolerance(test)
time = [0; 1];
result = compare_sample_values(time, [0; 1000], time, [0.001; 1000.05], 0.001, 1e-4);
verifyTrue(test, result.Passed);
verifyEqual(test, result.Samples, 2);
verifyEqual(test, result.FailedValues, 0);
end

function testSingleSampleMismatch(test)
time = [0; 1];
result = compare_sample_values(time, [1; 2], time, [1; 3], 1e-9, 1e-9);
verifyFalse(test, result.Passed);
verifyEqual(test, result.FailedValues, 1);
verifyEqual(test, result.MaxAbsError, 1);
end

function testIntegerValuesRemainExact(test)
expected = bitshift(uint64(1), 60);
result = compare_sample_values(0, expected, 0, expected + uint64(1), 0, 0);
verifyFalse(test, result.Passed);
end

function testNonfiniteOutputFails(test)
result = compare_sample_values(0, NaN, 0, NaN, 0, 0);
verifyFalse(test, result.Passed);
end

function testShiftedTimeGridFails(test)
verifyError(test, @() compare_sample_values([0; 1], [0; 0], ...
    [0; 1.01], [0; 0], 0, 0), 'simulink_to_c:SampleGrid');
end

function testTypeMismatchFails(test)
verifyError(test, @() compare_sample_values(0, 1, 0, single(1), 0, 0), ...
    'simulink_to_c:SignalShape');
end
