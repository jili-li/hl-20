function [summary,trace]=run_hl20_steering(mode,targetEast,enabled,halfStep)
%RUN_HL20_STEERING Track a parallel ground path on a dry northbound runway.
% [s,x]=run_hl20_steering("takeoff",-1)  % 1 m left of initial CG track
% [s,x]=run_hl20_steering("landing",1)   % 1 m right
% Set enabled=false to keep only the existing coordinated brake assist.
arguments
    mode (1,1) string {mustBeMember(mode,["takeoff","landing"])} = "landing"
    targetEast (1,1) double {mustBeReal,mustBeFinite,mustBeInRange(targetEast,-2,2)} = 0
    enabled (1,1) logical = true
    halfStep (1,1) logical = false
end
root=fileparts(mfilename('fullpath'));
model='hl20_runway_2025a';
assert(~bdIsLoaded(model),'Close the runway model before comparing controllers.');
load_system(fullfile(root,[model '.slx']));
cleanup=onCleanup(@()close_system(model,0));
ws=get_param(model,'ModelWorkspace');
gear=hl20AntiSkidProfile(hl20OleoProfile(evalin(ws,'lgWheelParameters')),true);
if enabled
    % Lateral offset (m), error gain (1/s), reference speed limit (m/s).
    gear(54:56,:)=repmat([targetEast;.35;.45],1,3);
end
dt=evalin(ws,'lgStep')/(1+double(halfStep));
scenario=1+double(mode=="landing");
duration=[180 40];
in=Simulink.SimulationInput(model);
in=in.setVariable('scenario',scenario,'Workspace',model);
in=in.setVariable('lgGrip',[.78;.72],'Workspace',model);
in=in.setVariable('lgStep',dt,'Workspace',model);
in=in.setVariable('lgWheelParameters',gear,'Workspace',model);
in=in.setModelParameter('StopTime',num2str(duration(scenario)));
trace=hl20BrakeWork(hl20Trace(sim(in)),gear);
trace.TargetEast_m=repmat(targetEast,height(trace),1);
trace.ErrorEast_m=targetEast-trace.East_m;
summary=checkHL20Runway(trace,scenario,duration(scenario));
if scenario==1
    k=find(trace.LeftContact | trace.RightContact | trace.NoseContact,1,'last')+1;
else
    k=find(trace.Speed_mps<.1,1);
end
summary.Enabled=enabled;
summary.Step_s=dt;
summary.TargetEast_m=targetEast;
summary.Evaluation_s=trace.Time_s(k);
summary.East_m=trace.East_m(k);
summary.Error_m=trace.ErrorEast_m(k);
summary.PeakSteer_deg=max(abs(trace.NoseAssist_deg));
summary.PeakRate_dps=max(abs(diff(trace.NoseAssist_deg)))/dt;
summary.PeakYaw_deg=max(abs(trace.Yaw_deg(1:k)));
summary.Yaw_deg=trace.Yaw_deg(k);
disp(summary);
end
