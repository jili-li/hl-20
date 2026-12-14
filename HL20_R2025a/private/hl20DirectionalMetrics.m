function summary=hl20DirectionalMetrics(x,surface,coordinated,dt)
% Independent braking on split grip may leave the straight rollout regime.
% Retain the excursion and path metrics for these failed reference cases.
duration=65+35*double(surface=="low");
assert(height(x)==round(duration/dt)+1 && max(abs(diff(x.Time_s)-dt))<1e-9);
contact=x.LeftContact | x.RightContact | x.NoseContact;
i=find(contact,1);
assert(~isempty(i) && ~x.NoseContact(i) && all(contact(i:end)));
j=find(x.Time_s>x.Time_s(i) & x.Speed_mps<.1,1);
assert(~isempty(j),'Run did not reach 0.1 m/s by the end of the simulation.');
assert(all(x.NoseBrakeTorque_Nm==0) && all(x.LeftBrakeTorque_Nm>=0 & x.LeftBrakeTorque_Nm<=13000) ...
    && all(x.RightBrakeTorque_Nm>=0 & x.RightBrakeTorque_Nm<=13000));
steer=x.NoseAssist_deg;
assert(max(abs(steer))<=5+1e-9 && max(abs(diff(steer)))/dt<=20+1e-7);
if ~coordinated,assert(all(steer==0));end
a=x(i:j,:);
fast=a.Speed_mps>6 & a.Brake>0;
% Include the full handover as a separate band. A lower high-speed
% peak alone would not rule out moving the oscillation below 6 m/s.
approach=fast & a.Speed_mps<=10;
handover=a.Brake>0 & a.Speed_mps>3 & a.Speed_mps<=6;
assert(any(approach) && any(handover),'Missing braking speed band.');
lock=dt*sum(fast & (abs(a.LeftSpin_radps)<1 | abs(a.RightSpin_radps)<1));
settled=all(x.Speed_mps(x.Time_s>duration-2)<.1);
summary=table(surface,coordinated,dt,x.Time_s(j),x.Path_m(j)-x.Path_m(i),...
    max(abs(a.East_m)),max(abs(a.Yaw_deg)),max(abs(a.R_dps)),max(abs(a.Mz_Nm(fast))),...
    max(abs(steer)),lock,settled,'VariableNames',{'Surface','Coordinated','Step_s',...
    'Stop_s','Path_m','PeakOffset_m','PeakHeading_deg','PeakYawRate_dps',...
    'PeakBrakingMz_Nm','PeakAssist_deg','Lock_s','Settled'});
summary.RmsMz6to10_Nm=sqrt(mean(a.Mz_Nm(approach).^2));
summary.RmsMz3to6_Nm=sqrt(mean(a.Mz_Nm(handover).^2));
summary.PeakMz3to6_Nm=max(abs(a.Mz_Nm(handover)));
end
