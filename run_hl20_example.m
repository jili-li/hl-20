function result = run_hl20_example(projectRoot, outputFolder, options)
%RUN_HL20_EXAMPLE Build and verify the official three-wheel ground reaction model.
arguments
    projectRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')), "models", "asbhl20")
    outputFolder (1,1) string = fullfile(fileparts(mfilename('fullpath')), "out", "hl20")
    options.ReferenceOnly (1,1) logical = false
end
assert(isfolder(projectRoot), 'hl20:MissingProject', ...
    'Provide the asbhl20 project folder from the MathWorks HL-20 example.');
sourceFolder = fileparts(mfilename('fullpath'));
addedSourcePath = ~any(strcmp(strsplit(path, pathsep), sourceFolder));
if addedSourcePath
    addpath(sourceFolder);
    restorePath = onCleanup(@() rmpath(sourceFolder));
end
activeProject = matlab.project.rootProject;
if isempty(activeProject)
    project = openProject(projectRoot);
    closeProject = onCleanup(@() close(project));
else
    [ok, info] = fileattrib(projectRoot);
    assert(ok && strcmp(activeProject.RootFolder, info.Name), ...
        'hl20:AnotherProject', 'Close the current MATLAB project before opening asbhl20.');
end

[cases, checks] = hl20_cases();
originalModel = build_hl20_model(outputFolder, false);
original = run_hl20_reference(originalModel, cases);
if options.ReferenceOnly
    result = original;
else
    sampledModel = build_hl20_model(outputFolder, true);
    result = simulink_to_c(sampledModel, outputFolder, Cases=cases, ...
        AbsTol=1e-8, RelTol=1e-10, PublishResult=false);
    result.OriginalReference = original;
    result.OriginalComparison = verify_hl20_original(original, result, cases);
    disp(result.Verification.Comparisons);
    disp(result.Verification.ModelCoverage);
    disp(result.Verification.CodeCoverage);
end
[result.Scenarios, result.Responses] = check_hl20_scenarios(result, cases, checks);
result.ExampleVerified = ~options.ReferenceOnly;
publish_result(result);
end
