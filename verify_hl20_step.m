function refined=verify_hl20_step(folder)
% Repeat the saved plant at half step and compare with the primary run.
root=fileparts(mfilename('fullpath'));
[ok,info]=fileattrib(folder);assert(ok);
folder=info.Name;
assert(isfile(fullfile(folder,'result.mat')),'Complete run_hl20_runway first.');
data=load(fullfile(folder,'result.mat'),'result');
base=data.result.Summary;
assert(data.result.Verified);
projectFolder=fullfile(root,'models','asbhl20');
project=matlab.project.rootProject;
if isempty(project)
    project=openProject(projectFolder);
    cleanupProject=onCleanup(@() close(project));
else
    assert(strcmp(project.RootFolder,projectFolder),'Close the other project first.');
end
src=fullfile(root,'gear');
if ~any(strcmp(strsplit(path,pathsep),src))
    addpath(src);
    restorePath=onCleanup(@() rmpath(src));
end
model='hl20_runway';
assert(~bdIsLoaded(model),'Close hl20_runway first.');
load_system(fullfile(folder,[model '.slx']));
closeModel=onCleanup(@() close_system(model,0));
ws=get_param(model,'ModelWorkspace');
assignin(ws,'lgStep',evalin(ws,'lgStep')/2);
durations=[180 40];
for j=1:2
    in=Simulink.SimulationInput(model);
    in=in.setVariable('scenario',j,'Workspace',model);
    in=in.setModelParameter('StopTime',num2str(durations(j)));
    trace=hl20Trace(sim(in));
    rows{j}=checkHL20Runway(trace,j,durations(j));
    fprintf('PASS half step case %d\n',j);
end
refined=vertcat(rows{:});
disp(refined);
writetable(refined,fullfile(folder,'half_step.csv'));
assert(all(abs(refined.Event_s-base.Event_s)<.05));
assert(all(abs(refined.GroundRun_m./base.GroundRun_m-1)<.01));
assert(all(abs(refined{:,8:11}./base{:,8:11}-1)<.05,'all'));
disp('PASS step refinement');
end
