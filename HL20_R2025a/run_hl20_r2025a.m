function result=run_hl20_r2025a(halfStep, strutModel, antiSkid)
%RUN_HL20_R2025A Simulate the exported model without opening the source project.
% run_hl20_r2025a() uses 1/1200 s. run_hl20_r2025a(true) uses 1/2400 s.
arguments
    halfStep (1,1) logical = false
    strutModel (1,1) string {mustBeMember(strutModel,["baseline","oleo"])} = "baseline"
    antiSkid (1,1) logical = false
end
root=fileparts(mfilename('fullpath'));
model='hl20_runway_2025a';
file=fullfile(root,[model '.slx']);
assert(~bdIsLoaded(model),'Close %s before running the independent tests.',model);
base=fullfile(root,'results');
if ~isfolder(base),mkdir(base);end
folder=tempname(base);mkdir(folder);
fprintf('MATLAB %s, results in %s\n',version('-release'),folder);
cfg=Simulink.fileGenControl('getConfig');
restore=onCleanup(@() Simulink.fileGenControl('setConfig','config',cfg));
cache=fullfile(folder,'cache');
Simulink.fileGenControl('set','CacheFolder',cache,'CodeGenFolder',cache,'createDir',true);
load_system(file);
cleanup=onCleanup(@() close_system(model,0));
assert(isempty(get_param(model,'DataDictionary')),'Unexpected data dictionary.');
ws=get_param(model,'ModelWorkspace');
gear=evalin(ws,'lgWheelParameters');
if strutModel=="oleo"
    gear=hl20OleoProfile(gear);
    assignin(ws,'lgWheelParameters',gear);
end
if antiSkid,gear=hl20AntiSkidProfile(gear);assignin(ws,'lgWheelParameters',gear);end
dt=evalin(ws,'lgStep')/(1+double(halfStep));
if halfStep,assignin(ws,'lgStep',dt);end
durations=[180 40];
names=["takeoff","landing"];
checks=cell(1,2);
for j=1:2
    in=Simulink.SimulationInput(model);
    in=in.setVariable('scenario',j,'Workspace',model);
    in=in.setModelParameter('StopTime',num2str(durations(j)));
    trace=hl20BrakeWork(hl20Trace(sim(in)),gear);
    assert(height(trace)==round(durations(j)/dt)+1 && max(abs(diff(trace.Time_s)-dt))<1e-9);
    save(fullfile(folder,names(j)+".mat"),'trace');
    checks{j}=checkHL20Runway(trace,j,durations(j));
    writetable(trace(1:round(.01/dt):end,:),fullfile(folder,names(j)+".csv"));
    fprintf('PASS %s, %d samples\n',names(j),height(trace));
end
summary=vertcat(checks{:});
writetable(summary,fullfile(folder,'summary.csv'));
result=struct('RunFolder',folder,'ModelFile',file,'Summary',summary,...
    'Release',version('-release'),'Step',dt,'StrutModel',strutModel,'AntiSkid',antiSkid,'Verified',true);
save(fullfile(folder,'result.mat'),'result');
disp(summary);
end
