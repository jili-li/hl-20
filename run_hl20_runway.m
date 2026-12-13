function result=run_hl20_runway()
%RUN_HL20_RUNWAY Rebuild and test the two closed-loop runway segments.
root=fileparts(mfilename('fullpath'));
projectFolder=fullfile(root,'models','asbhl20');
project=matlab.project.rootProject;
if isempty(project)
    project=openProject(projectFolder);
    closeProject=onCleanup(@() close(project));
else
    assert(strcmp(project.RootFolder,projectFolder),'Close the other project first.');
end
src=fullfile(root,'gear');
if ~any(strcmp(strsplit(path,pathsep),src))
    addpath(src);
    restorePath=onCleanup(@() rmpath(src));
end
base=fullfile(root,'out','runway');
if ~isfolder(base),mkdir(base);end
folder=tempname(base);mkdir(folder);
fprintf('Run folder %s\n',folder);
model='hl20_runway';
assert(~bdIsLoaded(model),'Please close hl20_runway before rebuilding.');
cleanup=onCleanup(@() closeLocal(model));
buildHL20Runway();
file=fullfile(folder,[model '.slx']);
save_system(model,file);
close_system(model,0);
load_system(file);
durations=[180 40];
names=["takeoff","landing"];
for j=1:2
    in=Simulink.SimulationInput(model);
    in=in.setVariable('scenario',j,'Workspace',model);
    in=in.setModelParameter('StopTime',num2str(durations(j)));
    out=sim(in);
    trace=hl20Trace(out);
    save(fullfile(folder,names(j)+".mat"),'trace');
    checks{j}=checkHL20Runway(trace,j,durations(j));
    writetable(trace(1:12:end,:),fullfile(folder,names(j)+".csv"));
    fprintf('PASS %s\n',names(j));
end
summary=vertcat(checks{:});
writetable(summary,fullfile(folder,'summary.csv'));
result=struct('RunFolder',folder,'ModelFile',file,'Summary',summary,'Verified',true);
save(fullfile(folder,'result.mat'),'result');
disp(summary);
end
function closeLocal(model)
if bdIsLoaded(model),close_system(model,0);end
end
