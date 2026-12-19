function checkHL20Steering(s)
% Numerical regression gates for the dry-runway comparison and archived CSV.
fields=["TargetEast_m","Evaluation_s","Step_s","East_m","Error_m", ...
    "PeakSteer_deg","PeakRate_dps","PeakYaw_deg","Yaw_deg","GroundRun_m"];
assert(height(s)==10 && all(isfinite(s{:,fields}),'all'));
assert(all(ismember(s.Enabled,[0 1])) && all(s.GroundRun_m>0));
assert(all(abs(s.TargetEast_m-s.East_m-s.Error_m)<1e-9));
assert(all(s.PeakSteer_deg>=0 & s.PeakSteer_deg<=5+1e-9));
assert(all(s.PeakRate_dps>=0 & s.PeakRate_dps<=20+1e-9));
for mode=["Takeoff","Landing"]
    group=s(string(s.Case)==mode,:);
    nominal=abs(group.Step_s-1/1200)<1e-10;
    off=group(nominal & ~group.Enabled,:);
    on=group(nominal & group.Enabled,:);
    fine=group(abs(group.Step_s-1/2400)<1e-10 & group.Enabled,:);
    assert(height(off)==1 && off.TargetEast_m==2);
    assert(isequal(sort(on.TargetEast_m),[-2;0;2]));
    assert(height(fine)==1 && fine.TargetEast_m==2);
    active=[on;fine];
    assert(all(abs(active.Error_m)<.1),'Ground tracking error exceeded 10 cm.');
    assert(all(abs(active.Error_m)<abs(active.TargetEast_m-off.East_m)), ...
        'Tracking did not improve over the no-tracking comparison.');
    assert(all(abs(active.Yaw_deg)<.1 & active.PeakYaw_deg<5));
    assert(all(abs(active.GroundRun_m/off.GroundRun_m-1)<.01));
    right=on(on.TargetEast_m==2,:);
    assert(abs(fine.East_m-right.East_m)<.01);
    assert(abs(fine.GroundRun_m/right.GroundRun_m-1)<.005);
end
end
