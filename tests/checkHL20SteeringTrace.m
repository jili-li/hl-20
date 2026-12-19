function s=checkHL20SteeringTrace(s,x)
% Check every integration sample, including transitions between air and ground.
checkHL20ContactTrace(x);
assert(height(x)==round(x.Time_s(end)/s.Step_s)+1);
assert(max(abs(diff(x.Time_s)-s.Step_s))<1e-9);
assert(~any(x.RetractRejected) && all(x.NoseBrakeTorque_Nm==0));
assert(all(x.TargetEast_m==s.TargetEast_m) && ...
    max(abs(x.ErrorEast_m-(s.TargetEast_m-x.East_m)))<1e-10);
a=x.NoseAssist_deg;
s.PeakNoseSide_N=max(abs(x.NoseSide_N));
s.PeakOffset_m=max(abs(x.East_m(x.Time_s<=s.Evaluation_s)));
assert(max(abs(a))<=5+1e-9 && max(abs(diff(a)))<=20*s.Step_s+1e-9);
if ~s.Enabled,return,end
% No increase in deflection after losing load. Allow finite recenter time.
inactive=x.NoseContact==0 | x.NoseGear_deg<98*.999 | x.Speed_mps<=3;
growth=diff(abs(a));
assert(all(growth(inactive(1:end-1))<=1e-10));
assert(abs(a(end))<1e-6);
if string(s.Case)=="Takeoff"
    assert(all(x.Brake==0));
    last=find(x.NoseContact,1,'last');
    assert(all(x.NoseLoad_N(x.Time_s>x.Time_s(last)+.1)==0));
else
    first=find(x.NoseContact,1);
    assert(all(a(1:first)==0));
end
if s.TargetEast_m~=0
    first=find(abs(a)>.05,1);
    assert(~isempty(first) && sign(a(first))==sign(s.TargetEast_m));
    assert(any(x.NoseContact & abs(x.NoseSide_N)>100));
end
end
