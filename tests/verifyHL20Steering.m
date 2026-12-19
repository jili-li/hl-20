function summary=verifyHL20Steering()
% Full dry-runway tests. Only the target controller changes in the off case.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root,'HL20_R2025a'));
verifyHL20SteeringRig();
summary=table;
for mode=["takeoff","landing"]
    for j=1:5
        targets=[2 -2 0 2 2];
        [s,x]=run_hl20_steering(mode,targets(j),j~=1,j==5);
        s=checkHL20SteeringTrace(s,x);
        summary=[summary;s]; %#ok<AGROW>
    end
end
checkHL20Steering(summary);
end
