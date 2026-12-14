function report=verifyHL20Interlock()
% Simulate command faults at first contact, during a bounce and after liftoff.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root,'gear'));
[base,initial]=hl20GearParameters();
report=table;
for oleo=[false true]
    gear=base;
    if oleo,gear=hl20OleoProfile(gear);end
    for hz=[1200 2400 4800]
        dt=1/hz;
        for extension=[1 .96]
            for leg=1:3
                % Only one wheel sees a 0.5 mm tire deflection. The strut
                % has not compressed yet, so a stroke-only guard misses it.
                state=initial;
                state(7,:)=extension;
                rise=-.5*ones(3,1);
                rise(leg)=0;
                h=gear(3,leg)+(1-extension)*gear(6,leg)-.0005;
                [next,w,status]=step(state,gear,dt,h,0,rise);
                retract=max(state(7,:)-next(7,:));
                assert(nnz(w(10,:))==1 && w(10,leg)==1);
                assert(isequal(next(7,:),state(7,:)) && all(status(1:2)==1));
                % Releasing ground contact must not replay a rejected UP.
                for j=1:round(.25*hz)
                    [next,~,status]=step(next,gear,dt,3,0,rise);
                    assert(isequal(next(7,:),state(7,:)) && status(2)==1);
                end
                assert(status(3)==0);
                [next,~,status]=step(next,gear,dt,3,1,rise);
                assert(~any(status) && all(next(7,:)>=state(7,:)));
                [moved,~,status]=step(next,gear,dt,3,0,rise);
                assert(~any(status) && all(moved(7,:)<next(7,:)));
                report=[report;table(oleo,hz,extension,leg,w(1,leg),retract, ...
                    'VariableNames',{'Oleo','Hz','Extension','LoadedLeg','Load_N','RetractedFraction'})]; %#ok<AGROW>
            end
        end
        verifyTiming(initial,gear,dt);
    end
end
disp(report);
end

function verifyTiming(initial,gear,dt)
flat=zeros(3,1);
% At exact tangency there is no tire force yet. Protect this first sample.
[state,w,status]=step(initial,gear,dt,gear(3,1),1,flat);
assert(all(w(1,:)==0) && isequal(status,[1 0 .2]));
n=round(.2/dt);
for k=1:n/2
    [state,~,status]=step(state,gear,dt,3,1,flat);
    assert(status(1)==1);
end
% A small local rise under the nose restarts the hold on all legs.
[state,~,status]=step(state,gear,dt,1.41,1,[0;0;.011]);
assert(status(3)==.2);
for k=1:n
    if k==n
        % Compare two selections from the same state at the last held tick.
        [early,~,flag]=step(state,gear,dt,3,0,flat);
        assert(flag(2)==1 && all(early(7,:)==1));
        [early,~,flag]=step(early,gear,dt,3,0,flat);
        assert(flag(3)==0 && flag(2)==1 && all(early(7,:)==1));
    end
    [state,~,status]=step(state,gear,dt,3,1,flat);
    assert(status(1)==1 && status(2)==0);
end
[next,~,status]=step(state,gear,dt,3,0,flat);
assert(~any(status) && all(next(7,:)<1));
% A ground command must not pull unequal extensions toward a common value.
state=initial;
state(7,:)=[1 .92 .87];
[next,~,status]=step(state,gear,dt,1.399,0,flat);
assert(isequal(next(7,:),state(7,:)) && status(2)==1);
[next,~,status]=step(next,gear,dt,1.399,1,flat);
assert(all(next(7,2:3)>state(7,2:3)) && status(1)==1 && status(2)==0);
% Cross slope alone can put just one main wheel on the pavement.
for signY=[-1 1]
    [next,~,~,w,~,flag]=landingGearStep(initial,1.418,eye(3),flat,flat,flat,...
        0,flat,[0;signY*.01],flat,flat,[.78;.72],[0;0;9.81],dt,gear);
    assert(nnz(w(10,:))==1 && w(10,1+(signY>0)) && flag(2)==1);
    assert(all(next(7,:)==1));
end
% Residual compression must protect even after the tire leaves the ground.
state=initial;
state(1,2)=.003;
[next,w,status]=step(state,gear,dt,3,0,flat);
assert(~any(w(10,:)) && status(2)==1 && all(next(7,:)==1));
end

function [next,w,status]=step(state,gear,dt,h,down,rise)
z=zeros(3,1);
[next,~,~,w,~,status]=landingGearStep(state,h,eye(3),z,z,z,down,z,...
    zeros(2,1),rise,z,[.78;.72],[0;0;9.81],dt,gear);
end
