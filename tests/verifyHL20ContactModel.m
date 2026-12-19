function x=verifyHL20ContactModel()
% Reproduce a light three-wheel contact in the released SLX without saving it.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root,'gear'));
model='hl20_runway_2025a';
assert(~bdIsLoaded(model),'Close the runway model before running the test.');
cfg=Simulink.fileGenControl('getConfig');
restore=onCleanup(@() Simulink.fileGenControl('setConfig','config',cfg));
cache=tempname;
Simulink.fileGenControl('set','CacheFolder',cache,'CodeGenFolder',cache,'createDir',true);
load_system(fullfile(root,'HL20_R2025a',[model '.slx']));
cleanup=onCleanup(@()close_system(model,0));
in=Simulink.SimulationInput(model);
in=in.setVariable('scenario',1,'Workspace',model);
in=in.setVariable('lgRunwayHeight',1e-4*ones(3,1),'Workspace',model);
in=in.setModelParameter('StopTime','0.02');
x=hl20Trace(sim(in));
checkHL20ContactTrace(x);
% Allow for ECEF-to-altitude roundoff on the first sample.
loadN=x{1,["LeftLoad_N","RightLoad_N","NoseLoad_N"]};
assert(max(abs(loadN-[200 200 150]))<.1);
assert(abs(x.Fz_N(1)+550)<.3 && abs(x.My_Nm(1)-65)<.5);
stroke=x{:,["LeftStroke_m","RightStroke_m","NoseStroke_m"]};
assert(all(stroke(1:2,:)==0,'all') && all(stroke(end,:)>0));
disp('PASS model light contact and release from the extension stop.');
end
