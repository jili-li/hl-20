function report=verifyHL20BrakeTrace(folder)
% Check the nominal dry-runway oleo + anti-skid landing at native sample rate.
data=load(fullfile(folder,'landing.mat'),'trace');
x=data.trace;
meta=load(fullfile(folder,'result.mat'),'result');
assert(meta.result.AntiSkid && meta.result.StrutModel=="oleo");
assert(all(x.NoseBrakeTorque_Nm==0 & x.NoseBrakeEnergy_J==0));
fast=x.Speed_mps>6 & x.Brake>0;
assert(any(fast));
request=13000*x.Brake;
% Independent response for a loaded wheel without slip regulation.
% If the dry case crosses the threshold this reference ceases to apply.
alpha=exp(-meta.result.Step/.10);
expected=filter(1-alpha,[1 -alpha],request);
report=table;
for side=["Left","Right"]
    torque=x.(side+"BrakeTorque_Nm");
    slip=x.(side+"Slip");
    energy=x.(side+"BrakeEnergy_J");
    contact=x.(side+"Contact")>0;
    assert(all(torque(~contact)==0) && all(torque>=0 & torque<=13000));
    assert(all(diff(energy)>=0) && energy(end)>0);
    peak=max(slip(fast));
    assert(peak<.05 && all(abs(x.(side+"Spin_radps")(fast))>=1));
    residual=max(abs(expected(fast)-torque(fast)));
    assert(residual<1e-6,'Unexpected deviation from first-order pressure buildup.');
    report=[report;table(side,peak,residual,energy(end)/1e6, ...
        'VariableNames',{'Side','PeakBrakingSlipAbove6mps','MaxTorqueResidual_Nm','BrakeWork_MJ'})]; %#ok<AGROW>
end
disp(report);
end
