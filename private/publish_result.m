function publish_result(result)
%PUBLISH_RESULT Write the manifest only after its data is complete.
target = fullfile(result.RunFolder, 'result.mat');
staged = string(tempname(result.RunFolder)) + ".mat";
cleanup = onCleanup(@() remove_staging_file(staged));
save(staged, 'result');
[ok, message] = movefile(staged, target);
assert(ok, 'simulink_to_c:PublishResult', 'Cannot publish %s. %s', target, message);
end

function remove_staging_file(path)
if isfile(path)
    delete(path);
end
end
