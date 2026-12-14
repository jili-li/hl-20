function summary = verifyHL20AntiSkid()
% Wheel/ground verification with prescribed straight attitude and no aero.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root,'gear'));
[baseline,state]=hl20GearParameters();
gear=hl20AntiSkidProfile(hl20OleoProfile(baseline));
settings=gear(:,1);
dt=1/1200;
[applied,pressure]=hl20AntiSkid(.8,1,0,60,0,dt,settings);
assert(applied==0 && pressure==0,'Touchdown inhibit failed.');
[applied,pressure]=hl20AntiSkid(.8,1,4e4,60,0,dt,settings);
assert(applied<.8 && pressure==applied,'Locked wheel pressure must decrease.');
[applied,~]=hl20AntiSkid(.1,.8,4e4,2,0,dt,settings);
assert(applied>.1 && applied<.8,'Low-speed handover must restore requested pressure.');
[applied,~]=hl20AntiSkid(.1,.8,4e4,-20,-20,dt,settings);
assert(applied>.1,'Reverse rolling sign convention is inconsistent.');
surfaces=["dry","wet surrogate","split friction"];
grip={repmat([.78;.72],1,3), repmat([.24;.22],1,3), [.24 .78 .78;.22 .72 .72]};
summary=table;
for k=1:numel(surfaces)
    noControl=rig(gear(1:32,:),state,grip{k},dt);
    active=rig(gear,state,grip{k},dt);
    fine=rig(gear,state,grip{k},dt/2);
    assert(abs(active.Distance_m/fine.Distance_m-1)<.05,'Stop-distance sensitivity exceeds verification gate.');
    if k>1
        assert(active.Stop_s<noControl.Stop_s && ...
            max(active.Lock_s)<.1*max(noControl.Lock_s),'Low-grip anti-skid did not reduce sustained lock.');
    end
    if k==3
        assert(active.MeanTorque_Nm(1)<.85*active.MeanTorque_Nm(2), ...
            'Low-grip wheel must shed more brake torque.');
    end
    rows=[noControl;active;fine];
    rows.Surface=repmat(surfaces(k),3,1);
    rows.Control=["direct";"anti-skid";"anti-skid half step"];
    summary=[summary;rows]; %#ok<AGROW>
end
disp(summary)
end

function row=rig(gear,state,grip,dt)
% Vertical and attitude fixtures isolate braking across identical surfaces.
mass=11739;
speed=55;
state(1,:)=.1;
state(3,:)=speed./(gear(7,:)-.02);
distance=0;
locked=zeros(1,2);
torqueSum=zeros(1,2);
fastSamples=0;
peakYaw=0;
for k=1:round(100/dt)
    [state,force,moment,wheel,torque]=landingGearStep(state,1.28,eye(3), ...
        [speed;0;0],zeros(3,1),[1;1;0],1,zeros(3,1),zeros(2,1), ...
        zeros(3,1),zeros(3,1),grip,[0;0;9.81],dt,gear);
    assert(all(isfinite(torque)) && all(torque>=0) && all(torque<=gear(22,:)) ...
        && torque(3)==0,'Unexpected brake torque.');
    if speed>6
        locked=locked+dt*(abs(wheel(4,1:2))<1);
        torqueSum=torqueSum+torque(1:2);
        fastSamples=fastSamples+1;
        peakYaw=max(peakYaw,abs(moment(3)));
    end
    after=speed+dt*force(1)/mass;
    distance=distance+dt*(speed+after)/2;
    speed=after;
    if speed<.5,break,end
end
assert(speed<.5,'Brake rig did not reach low-speed endpoint.');
row=table(k*dt,distance,locked,torqueSum/fastSamples,peakYaw, ...
    'VariableNames',{'Stop_s','Distance_m','Lock_s','MeanTorque_Nm','PeakYaw_Nm'});
end
