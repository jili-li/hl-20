function report=verifyHL20WheelPrediction()
% Compare the same coordinated brake rig with and without wheel-speed lead.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root,'gear'));
[base,state]=hl20GearParameters();
gear=hl20AntiSkidProfile(hl20OleoProfile(base),true);
state(1,:)=.1;
dt=1/1200;
legacy=gear(1:50,:);
assert(gear(51,1)>0 && gear(52,1)>gear(37,1) && gear(53,1)>gear(52,1));
% At and above the fade-out speed old and new outputs must be identical.
for v=[gear(53,1),55]
    state(3,:)=.9*v./(gear(7,:)-.02);
    state(8,1:2)=.4;
    assert(isequal(step(state,gear,v,dt,.24),step(state,legacy,v,dt,.24)));
end
% A stopped or counter-rotating wheel must continue to dump pressure.
for v=[-8 8]
    for omega=[0 -sign(v)*2]
        state(3,:)=omega;
        next=step(state,gear,v,dt,.24);
        assert(max(abs(next(8,1:2)-.4*exp(-dt/gear(39,1))))<1e-12);
    end
end
% A frozen-height, straight-running, low-grip rig decelerates at 2 m/s^2.
% The wheel slip and brake pressure evolve in the production integrator.
report=table;
for hz=[1200 2400 4800]
    for mu=[.24 .4]
        for ms=[0 2 4 6]
            profile=gear;
            profile(51,:)=ms/1000;
            samples=decelerate(profile,state,hz,mu);
            report=[report;table(hz,mu,ms,std(samples(:,1)),std(samples(:,2)),...
                std(samples(:,3)),mean(samples(:,2)),...
                'VariableNames',{'Hz','LongitudinalMu','Lead_ms','SlipStd',...
                'ForceStd_N','TorqueStd_Nm','MeanForce_N'})]; %#ok<AGROW>
        end
    end
end
disp(report)
old=report(report.Lead_ms==0,:);
active=report(report.Lead_ms==1000*gear(51,1),:);
assert(height(active)==height(old));
assert(all(active.ForceStd_N<.1*old.ForceStd_N));
assert(all(active.SlipStd<.1*old.SlipStd));
assert(all(abs(active.MeanForce_N./old.MeanForce_N-1)<.05));
end

function samples=decelerate(gear,state,hz,mu)
state(:)=0;
state(7,:)=1;
state(1,:)=.1;
state(3,:)=22./(gear(7,:)-.02);
samples=zeros(2*hz,3);
for i=1:8*hz
    v=22-2*(i-1)/hz;
    [state,~,~,wheel,torque]=step(state,gear,v,1/hz,mu);
    if i>6*hz
        samples(i-6*hz,:)=[wheel(7,1) wheel(5,1) torque(1)];
    end
end
assert(all(isfinite(samples),'all') && max(samples(:,1))<1);
end

function [state,F,M,wheel,torque]=step(state,gear,v,dt,mu)
[state,F,M,wheel,torque]=landingGearStep(state,1.28,eye(3),[v;0;0],zeros(3,1),...
    [.68;.68;0],1,zeros(3,1),zeros(2,1),zeros(3,1),zeros(3,1),...
    [mu;.22],[0;0;9.81],dt,gear);
end
