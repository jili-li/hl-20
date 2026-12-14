function x=verifyHL20GroundCommand()
% Exercise an erroneous UP selection through the exported Simulink model.
% Only the pilot in memory is changed. Never save a fault-injected model.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root,'gear'));
model='hl20_runway_2025a';
assert(~bdIsLoaded(model),'Close the runway model before injecting the command.');
cfg=Simulink.fileGenControl('getConfig');
restore=onCleanup(@() Simulink.fileGenControl('setConfig','config',cfg));
cache=tempname;
Simulink.fileGenControl('set','CacheFolder',cache,'CodeGenFolder',cache,'createDir',true);
load_system(fullfile(root,'HL20_R2025a',[model '.slx']));
cleanup=onCleanup(@() close_system(model,0));
pilot=find(sfroot,'-isa','Stateflow.EMChart','Name','Test pilot');
pilot=pilot(startsWith(string({pilot.Path}),[model '/']));
assert(isscalar(pilot) && count(string(pilot.Script),'down=true;')==1);
pilot.Script=strrep(pilot.Script,'down=true;','down=(t>=0.10);');
in=Simulink.SimulationInput(model);
in=in.setVariable('scenario',1,'Workspace',model);
in=in.setModelParameter('StopTime','0.5');
x=hl20Trace(sim(in));
angles=x{: ,["LeftGear_deg","RightGear_deg","NoseGear_deg"]};
assert(all(angles==98,'all'),'Gear moved during a ground UP selection.');
assert(all(x.RetractInhibited) && all(x.RetractRejected(x.Time_s<.1)) ...
    && ~any(x.RetractRejected(x.Time_s>.1)),'Command rejection or reset failed.');
assert(any(x.LeftContact & x.RightContact & x.NoseContact));
end
