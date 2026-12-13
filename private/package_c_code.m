function archive = package_c_code(model, runFolder, codeFolder)
%PACKAGE_C_CODE Include generated source and dependent headers in an archive.
archive = fullfile(runFolder, model + "_c.zip");
original = pwd;
restoreFolder = onCleanup(@() cd(original));
cd(codeFolder);
data = load('buildInfo.mat', 'buildInfo');
packNGo(data.buildInfo, 'packType', 'hierarchical', ...
    'fileName', char(archive));
assert(isfile(archive), 'simulink_to_c:MissingPackage', ...
    'Expected a generated C package at %s.', archive);
end
