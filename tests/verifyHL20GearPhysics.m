function report = verifyHL20GearPhysics()
% Analytical checks and a two-mass vertical drop rig using the production kernel.
root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root,'gear'));
[base,state] = hl20GearParameters();
gear = hl20OleoProfile(base);
assert(all(gear(28,:)>0) && all(gear(30,:)>gear(15,:)));
for j=1:3
    p=gear(:,j);
    [force,zeroDamping]=hl20OleoForce(.10,0,p);
    assert(abs(force-(.10*p(10)+.10^2*p(11)))<1e-8 && zeroDamping==0);
    dx=1e-6;
    numericSlope=(hl20OleoForce(.1+dx,0,p)-hl20OleoForce(.1-dx,0,p))/(2*dx);
    assert(abs(numericSlope-(p(10)+.2*p(11)))<.01);
    for x=[0 .1 .25 .32]
        for rate=-2:.25:2
            [spring,damper]=hl20OleoForce(x,rate,p);
            assert(spring>0 && damper*rate>=0);
        end
    end
end
velocities=[1 1.738 3.048 3.6576];
report=table;
for sink=velocities
    coarse=dropRig(sink,1/1200,gear,state);
    fine=dropRig(sink,1/2400,gear,state);
    assert(max(abs(coarse(1:2)./fine(1:2)-1))<.05,'Drop mesh refinement failed.');
    report=[report; array2table([sink coarse fine], 'VariableNames', ...
        {'Sink_mps','Peak_N','Stroke_m','Residual_N','FinePeak_N','FineStroke_m','FineResidual_N'})]; %#ok<AGROW>
end
disp(report)
end

function result=dropRig(sink,dt,gear,state)
% Main-wheel effective mass covers one side of a symmetric, no-lift drop.
mass=4600;
height=1.4+0.03;
down=sink;
p=gear(:,1);
peak=0;
stroke=0;
for k=1:round(15/dt)
    [state,~,~,wheel]=landingGearStep(state,height,eye(3),[0;0;down],zeros(3,1), ...
        zeros(3,1),1,zeros(3,1),zeros(2,1),[0;-10;-10],zeros(3,1), ...
        [.78;.72],[0;0;9.81],dt,gear);
    assert(all(isfinite(wheel),'all') && wheel(1,1)>=0 && all(wheel(1,2:3)==0));
    peak=max(peak,wheel(1,1));
    stroke=max(stroke,wheel(3,1));
    % Kernel support includes unsprung weight. Use the same convention as
    % the aircraft, with total (sprung plus unsprung) mass as denominator.
    down=down+dt*(9.81-wheel(2,1)/mass);
    height=height-dt*down;
end
residual=abs(wheel(1,1)-mass*9.81);
fprintf("sink %g step %g peak %g stroke %g residual %g\n",sink,dt,peak,stroke,residual);
assert(stroke>0 && stroke<p(15) && peak>mass*9.81 && residual<.003*mass*9.81);
result=[peak stroke residual];
end
