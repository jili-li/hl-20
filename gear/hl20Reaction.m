function [next,FM,WOW,GearCmprs,WheelSpeed,GearPos,wheels] = hl20Reaction(state,ground,down,brake,alt,DCM,Vb,pqr,gear,dt,steering,slope,rise,rate,grip)
%#codegen
% Vehicle DCMbe maps NED to body. Scalar brake acts on both main wheels.
[next,F,M,wheels]=landingGearStep(state,double(alt)-double(ground),DCM.', ...
    DCM.'*Vb(:),pqr,[brake;brake;0],down,steering,slope,rise,rate,grip,[0;0;9.81],dt,gear);
FM=[F;M];
WOW=wheels(10,:).' > 0;
GearCmprs=wheels(3,:).';
WheelSpeed=wheels(4,:).';
GearPos=state(7,:).'*98;
end
