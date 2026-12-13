function result = simulink_to_c(modelFile, outputFolder, options)
%SIMULINK_TO_C Generate ERT C code and optionally verify it against Simulink.
% Each test case provides Name, StopTime, and a Dataset in Inputs.
arguments
    modelFile (1,1) string
    outputFolder (1,1) string
    options.Cases (1,:) struct = struct('Name', {}, 'StopTime', {}, 'Inputs', {})
    options.Coverage (1,1) logical = true
    options.PublishResult (1,1) logical = true
    options.AbsTol (1,1) double {mustBeFinite, mustBeNonnegative} = 1e-10
    options.RelTol (1,1) double {mustBeFinite, mustBeNonnegative} = 1e-9
end

[~, model, extension] = fileparts(modelFile);
assert(isfile(modelFile) && any(extension == [".slx", ".mdl"]), ...
    'simulink_to_c:ModelFile', 'Provide a Simulink .slx or .mdl file.');
[ok, info] = fileattrib(modelFile);
assert(ok, 'simulink_to_c:ModelFile', 'Cannot resolve %s.', modelFile);
modelFile = string(info.Name);

wasLoaded = bdIsLoaded(model);
if wasLoaded
    assert(strcmp(get_param(model, 'FileName'), modelFile), ...
        'simulink_to_c:ModelNameConflict', 'A different model named %s is loaded.', model);
    assert(strcmp(get_param(model, 'Dirty'), 'off'), ...
        'simulink_to_c:DirtyModel', 'Save %s before building.', model);
end
load_system(modelFile);
if ~wasLoaded
    closeModel = onCleanup(@() close_system(model, 0));
end
assert(strcmp(get_param(model, 'BlockDiagramType'), 'model'), ...
    'simulink_to_c:NotModel', 'Provide a standalone model or a subsystem test model.');
assert(strcmp(get_param(model, 'SolverType'), 'Fixed-step'), ...
    'simulink_to_c:Solver', 'Configure the model with its intended fixed-step solver.');
validate_cases(model, options.Cases);

if ~isfolder(outputFolder)
    [ok, message] = mkdir(outputFolder);
    assert(ok, 'simulink_to_c:OutputFolder', '%s', message);
end
[ok, info] = fileattrib(outputFolder);
assert(ok, 'simulink_to_c:OutputFolder', 'Cannot resolve %s.', outputFolder);
runFolder = string(tempname(info.Name));
[ok, message] = mkdir(runFolder);
assert(ok, 'simulink_to_c:OutputFolder', '%s', message);
fprintf('Simulink C build directory: %s\n', runFolder);

previousFolders = Simulink.fileGenControl('getConfig');
restoreFolders = onCleanup(@() Simulink.fileGenControl( ...
    'setConfig', 'config', previousFolders));
Simulink.fileGenControl('set', 'CacheFolder', fullfile(runFolder, 'cache'), ...
    'CodeGenFolder', fullfile(runFolder, 'code'), 'createDir', true);

sourceConfig = getActiveConfigSet(model);
previousConfig = get_param(sourceConfig, 'Name');
if isa(sourceConfig, 'Simulink.ConfigSetRef')
    sourceConfig = getRefConfigSet(sourceConfig);
end
buildConfig = copy(sourceConfig);
set_param(buildConfig, 'Name', 'C Export');
attachConfigSet(model, buildConfig, true);
buildConfigName = get_param(buildConfig, 'Name');
restoreConfig = onCleanup(@() restore_configuration( ...
    model, previousConfig, buildConfigName));
setActiveConfigSet(model, buildConfigName);

set_param(buildConfig, 'SystemTargetFile', 'ert.tlc', 'TargetLang', 'C', ...
    'PortableWordSizes', 'on', 'SupportContinuousTime', 'on', ...
    'GenerateSampleERTMain', 'off', 'GenerateReport', 'on', ...
    'LaunchReport', 'off', 'RTWVerbose', 'off');
result = struct('Model', model, 'ModelFile', modelFile, ...
    'MATLABRelease', string(version('-release')), 'RunFolder', runFolder, ...
    'Solver', string(get_param(buildConfig, 'Solver')), ...
    'FixedStep', string(get_param(buildConfig, 'FixedStep')), ...
    'AbsTol', options.AbsTol, 'RelTol', options.RelTol, 'Verified', false);
if isempty(options.Cases)
    set_param(buildConfig, 'GenCodeOnly', 'on');
    slbuild(model);
else
    set_param(buildConfig, 'GenCodeOnly', 'off');
    result.Verification = verify_c(model, options.Cases, runFolder, options);
    result.Verified = all(result.Verification.Comparisons.Passed);
end

build = RTW.getBuildDir(model);
result.CodeFolder = string(build.BuildDirectory);
result.Header = fullfile(result.CodeFolder, model + ".h");
result.Source = fullfile(result.CodeFolder, model + ".c");
assert(isfile(result.Header) && isfile(result.Source), ...
    'simulink_to_c:MissingCode', 'Expected generated C and header for %s.', model);
result.Package = package_c_code(model, runFolder, result.CodeFolder);
if options.PublishResult
    publish_result(result);
end
assert(isempty(options.Cases) || result.Verified, ...
    'simulink_to_c:Mismatch', 'Normal and SIL outputs differ. See %s.', runFolder);
end

function restore_configuration(model, previousConfig, buildConfigName)
if ~bdIsLoaded(model)
    return
end
setActiveConfigSet(model, previousConfig);
detachConfigSet(model, buildConfigName);
set_param(model, 'Dirty', 'off');
end
