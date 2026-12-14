function report=verifyHL20Coordination()
% Prescribed-attitude comparison to isolate brake-induced yaw under split grip.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root,'gear'));
[base,state]=hl20GearParameters();
profile=hl20OleoProfile(base);
independent=hl20AntiSkidProfile(profile);
coordinated=hl20AntiSkidProfile(profile,true);
p=coordinated(:,1);
dt=1/1200;
% A pressure cap must never command faster release than full valve dump.
assert(abs(hl20AntiSkid(.6,1,4e4,55,55,dt,p,0)-.6*exp(-dt/p(39)))<1e-12);
assert(hl20AntiSkid(.6,1,0,55,55,dt,p,1)==0);
assert(hl20AntiSkid(.6,1,4e4,55,0,dt,p,.9)<.6);
report=table;
for grip=[.24 .40 .55 .78]
    a=stopTrial(state,independent,grip,dt);
    b=stopTrial(state,coordinated,grip,dt);
    c=stopTrial(state,coordinated,grip,dt/2);
    assert(abs(b(1)/c(1)-1)<.01,'Distance changed by more than 1 percent at half step.');
    if grip<.78
        assert(max(b(2),c(2))<a(2) && max(b(3),c(3))<a(3), ...
            'Split-friction yaw moment or its absolute integral did not decrease.');
    else
        % Isolate steering and pressure balancing from the wheel predictor.
        % Identical wheel-speed feedback must give bit-identical straight runs.
        noSteer=coordinated;
        noSteer(40,:)=0;
        predictionOnly=stopTrial(state,noSteer,grip,dt);
        legacy=stopTrial(state,coordinated(1:50,:),grip,dt);
        assert(isequal(a,legacy),'Original symmetric rig braking changed.');
        assert(isequal(predictionOnly,b) && all(b(2:3)==0) && all(c(2:3)==0), ...
            'Symmetric rig introduced directional action.');
        assert(abs(b(1)/a(1)-1)<.01,'Symmetric stop distance changed by over 1 percent.');
    end
    report=[report;table(grip,a(1),b(1),c(1),a(2),b(2),c(2),a(3),b(3),c(3), ...
        'VariableNames',{'LeftMu','Independent_m','Coordinated_m','Fine_m',...
        'IndependentPeak_Nm','CoordinatedPeak_Nm','FinePeak_Nm',...
        'IndependentAbsImpulse_Nms','CoordinatedAbsImpulse_Nms','FineAbsImpulse_Nms'})]; %#ok<AGROW>
end
disp(report)
end

function out=stopTrial(state,gear,mu,dt)
grip=[mu .78 .78;mu*.72/.78 .72 .72];
if mu==.24,grip(2,1)=.22;end
if mu==.78,grip(2,1)=.72;end
v=55;
state(1,:)=.1;
state(3,:)=v./(gear(7,:)-.02);
distance=0; peak=0; impulse=0;
for i=1:round(90/dt)
    [state,F,M,w,T]=landingGearStep(state,1.28,eye(3),[v;0;0],zeros(3,1),...
        [1;1;0],1,zeros(3,1),zeros(2,1),zeros(3,1),zeros(3,1),grip,[0;0;9.81],dt,gear);
    assert(all(isfinite(T)) && all(T>=0 & T<=gear(22,:)) && T(3)==0);
    if v>6
        peak=max(peak,abs(M(3)));
        impulse=impulse+dt*abs(M(3));
        assert(all(abs(w(4,1:2))>1),'Main wheel lock.');
    end
    new=v+dt*F(1)/11739;
    distance=distance+dt*(v+new)/2;
    v=new;
    if v<.5,break,end
end
assert(v<.5);
out=[distance peak impulse];
end
