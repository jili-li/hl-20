function [applied,pressure] = hl20AntiSkid(previous,request,loadN,groundSpeed,wheelSpeed,dt,p,ceiling)
%#codegen
% First-order pressure response with individual-wheel brake release and recovery.
% Signed wheel peripheral speed is compared with ideal ground speed.
if loadN <= p(27)
    applied=0;
    pressure=0;
    return
end
speed=abs(groundSpeed);
direction=sign(groundSpeed);
slip=max(0,(speed-direction*wheelSpeed)/max(speed,.25));
blend=min(1,max(0,(speed-p(36))/(p(37)-p(36))));
release=min(1,max(0,(slip-p(34))/(p(35)-p(34))));
if nargin<8, ceiling=1; end
target=request*(1-blend*release);
if target<previous
    lag=p(39);
else
    lag=p(38);
end
pressure=target+(previous-target)*exp(-dt/lag);
% Enforce the differential ceiling on the predicted pressure, so common
% pressure can rise normally. Even a zero ceiling cannot bypass valve lag.
if pressure>ceiling
    pressure=max(ceiling,previous*exp(-dt/p(39)));
end
applied=pressure;
end
