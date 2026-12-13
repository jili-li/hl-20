function [left,right,rudder,down,brake,throttle,gravity,log] = hl20Pilot(t,alt,Vb,eul,pqr,DCM,wow,settings)
%#codegen
% Feedback pilot for a still-air runway test. Controls only; no state overrides.
scenario=settings(1);
rotationTime=settings(2);
Ve=DCM.'*Vb(:);
gravity=DCM*[0;0;9.81*settings(3)];
V=hypot(Ve(1),Ve(2));
att=eul(:)*180/pi;
rates=pqr(:)*180/pi;
persistent touchdown
if isempty(touchdown), touchdown=-1;end
down=true;
brake=0;
if scenario==1
    throttle=double(t>=1);
    target=min(21,max(0,(t-rotationTime)*12));
    if alt>2.5, down=false;end
else
    throttle=0;
    target=14+min(4,max(0,(125-V)*.22));
    if touchdown<0 && any(wow),touchdown=t;end
    if touchdown>=0
        target=max(0,16-9*(t-touchdown));
        brake=0.68*double(wow(3))*min(1,max(0,t-touchdown-1));
    end
end
elevator=max(-54,min(54, 4*(att(2)-target)+1.6*rates(2)+10));
aileron=max(-12,min(12,-1.3*att(1)-.5*rates(1)));
left=(elevator+aileron)/2;
right=(elevator-aileron)/2;
rudder=max(-20,min(20,2*att(3)+1.2*rates(3)));
log=[alt;Ve(:);att;rates;double(reshape(wow,3,1));elevator;throttle;brake];
end
