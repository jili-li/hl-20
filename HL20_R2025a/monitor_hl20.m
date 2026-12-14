function trace=monitor_hl20(mode, strutModel, antiSkid)
%MONITOR_HL20 Open the flight displays for one run. Model stays open.
% monitor_hl20("landing") or monitor_hl20("takeoff")
arguments
    mode (1,1) string {mustBeMember(mode,["takeoff","landing"])} = "landing"
    strutModel (1,1) string {mustBeMember(strutModel,["baseline","oleo"])} = "baseline"
    antiSkid (1,1) logical = false
end
root=fileparts(mfilename('fullpath'));
model='hl20_runway_2025a';
file=fullfile(root,[model '.slx']);
if ~bdIsLoaded(model)
    load_system(file);
end
assert(strcmp(get_param(model,'FileName'),file),'Close the other copy of the model first.');
panel=[model '/Flight Monitor'];
assert(getSimulinkBlockHandle(panel)~=-1,'Close and reload the updated model first.');
if usejava('desktop')
    open_system(panel);
    drawnow
end
scenario=1+double(mode=="landing");
durations=[180 40];
in=Simulink.SimulationInput(model);
in=in.setVariable('scenario',scenario,'Workspace',model);
in=in.setModelParameter('StopTime',num2str(durations(scenario)));
workspace=get_param(model,'ModelWorkspace');
gear=evalin(workspace,'lgWheelParameters');
if strutModel=="oleo"
    gear=hl20OleoProfile(gear);
    in=in.setVariable('lgWheelParameters',gear,'Workspace',model);
end
if antiSkid
    gear=hl20AntiSkidProfile(gear);
    in=in.setVariable('lgWheelParameters',gear,'Workspace',model);
end
trace=hl20BrakeWork(hl20Trace(sim(in)),gear);
disp(checkHL20Runway(trace,scenario,durations(scenario)));
end
