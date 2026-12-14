function [next,FM,WOW,GearCmprs,WheelSpeed,GearPos,wheels] = hl20Reaction(state,ground,down,brake,alt,DCM,Vb,pqr,gear,dt,steering,slope,rise,rate,grip)
%#codegen
% Vehicle DCMbe maps NED to body. Scalar brake acts on both main wheels.
[next,F,M,contact,brakeTorque,interlock]=landingGearStep(state,double(alt)-double(ground),DCM.', ...
    DCM.'*Vb(:),pqr,[brake;brake;0],down,steering,slope,rise,rate,grip,[0;0;9.81],dt,gear);
FM=[F;M];
WOW=contact(10,:).' > 0;
GearCmprs=contact(3,:).';
WheelSpeed=contact(4,:).';
GearPos=state(7,:).'*98;
wheels=[contact;brakeTorque;state(9,:);interlock];
end
