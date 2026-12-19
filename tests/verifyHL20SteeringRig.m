function verifyHL20SteeringRig()
% Exercise the nose actuator with prescribed CG motion and no brake input.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root,'gear'));
[base,state]=hl20GearParameters();
p=hl20AntiSkidProfile(hl20OleoProfile(base),true);
state(1,:)=.10;
state(3,:)=12./(p(7,:)-.02);
for dt=[1/1200 1/2400]
    assert(step(state,p,12,0,dt)==0);
    for side=[-1 1]
        gear=p;
        gear(54:56,:)=repmat([side*2;.35;.45],1,3);
        [angle,next]=step(state,gear,12,0,dt);
        assert(abs(angle-side*dt*gear(50,1))<1e-12);
        assert(step(state,gear,3,0,dt)==0 && step(state,gear,-12,0,dt)==0);
        % A compressed strut alone does not authorize steering.
        airborne=next;
        [reset,~,wheel]=step(airborne,gear,12,0,dt,2);
        assert(abs(reset)<abs(angle) && all(wheel([1 5 6],3)==0));
        rebound=state;
        rebound(2,3)=15;
        [reset,~,wheel]=step(rebound,gear,12,0,dt);
        assert(reset==0 && wheel(1,3)==0);
        partial=state;
        partial(7,3)=.99;
        [reset,~,wheel]=step(partial,gear,12,0,dt);
        assert(reset==0 && wheel(10,3)==1);
        % Integrate once per interval, including before touchdown.
        [~,x]=step(state,gear,12,1,dt,2);
        assert(x(12,1)==0);
        [~,x]=step(x,gear,12,3,dt,2);
        assert(abs(x(12,1)-2*dt)<1e-12);
        % At the target, zero drift requires no steering. Beyond it,
        % the controller must reverse its request.
        x=state;
        x(12,1)=side*2;
        assert(step(x,gear,12,0,dt)==0);
        x(12,1)=side*2.5;
        assert(side*step(x,gear,12,0,dt)<0);
    end
end
disp('PASS steering direction, speed, unloaded nose, rebound, extension and position memory.');
end

function [angle,next,wheel]=step(state,gear,v,east,dt,h)
if nargin<6,h=1.28;end
z=zeros(3,1);
[next,~,~,wheel]=landingGearStep(state,h,eye(3),[v;east;0],z,z,1,z,...
    zeros(2,1),z,z,[.78;.72],[0;0;9.81],dt,gear);
angle=next(9,3);
end
