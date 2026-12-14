function [summary,trace]=run_hl20_directional(surface,coordinated,halfStep)
%RUN_HL20_DIRECTIONAL Northbound oleo landing on a per-wheel friction map.
% [stats,x]=run_hl20_directional("leftLow",true,false)
% Set coordinated=false to reproduce the independent anti-skid comparison.
arguments
    surface (1,1) string {mustBeMember(surface,["leftLow","rightLow","dry","low"])} = "leftLow"
    coordinated (1,1) logical = true
    halfStep (1,1) logical = false
end
root=fileparts(mfilename('fullpath'));
model='hl20_runway_2025a';
assert(~bdIsLoaded(model),'Close the runway model before comparing controllers.');
load_system(fullfile(root,[model '.slx']));
cleanup=onCleanup(@()close_system(model,0));
ws=get_param(model,'ModelWorkspace');
gear=hl20AntiSkidProfile(hl20OleoProfile(evalin(ws,'lgWheelParameters')),coordinated);
grip=repmat([.78;.72],1,3);
switch surface
    case "leftLow"
        grip(:,1)=[.24;.22];
    case "rightLow"
        grip(:,2)=[.24;.22];
    case "low"
        grip=repmat([.24;.22],1,3);
end
dt=evalin(ws,'lgStep')/(1+double(halfStep));
in=Simulink.SimulationInput(model);
in=in.setVariable('scenario',2,'Workspace',model);
in=in.setVariable('lgGrip',grip,'Workspace',model);
in=in.setVariable('lgStep',dt,'Workspace',model);
in=in.setVariable('lgWheelParameters',gear,'Workspace',model);
duration=65+35*double(surface=="low");
in=in.setModelParameter('StopTime',num2str(duration));
trace=hl20BrakeWork(hl20Trace(sim(in)),gear);
summary=hl20DirectionalMetrics(trace,surface,coordinated,dt);
disp(summary);
end
