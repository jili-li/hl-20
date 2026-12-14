function checkHL20Directional(s)
% Apply the same gates to a freshly simulated or archived full comparison.
assert(height(s)==11 && all(isfinite(s{:,3:11}),'all'));
for surface=["leftLow","rightLow","dry","low"]
    group=s(string(s.Surface)==surface,:);
    base=group(group.Coordinated==0,:);
    active=group(group.Coordinated==1 & abs(group.Step_s-1/1200)<1e-10,:);
    assert(height(base)==1 && height(active)==1 && abs(base.Step_s-1/1200)<1e-10);
    if surface=="dry"
        assert(height(group)==2 && abs(active.Path_m/base.Path_m-1)<.02);
    else
        fine=group(group.Coordinated==1 & abs(group.Step_s-1/2400)<1e-10,:);
        assert(height(group)==3 && height(fine)==1);
        % A spinning reference has no valid straight-line stopping distance.
        % Compare trajectory errors and step convergence instead.
        assert(max(active.PeakOffset_m,fine.PeakOffset_m)<.1*base.PeakOffset_m);
        assert(max(active.PeakHeading_deg,fine.PeakHeading_deg)<.1*base.PeakHeading_deg);
        assert(abs(fine.Path_m/active.Path_m-1)<.01);
        assert(abs(fine.PeakOffset_m-active.PeakOffset_m)<.1);
    end
end
selected=s(s.Coordinated==1,:);
assert(all(selected.Settled & selected.Lock_s==0));
assert(all(selected.PeakOffset_m<10 & selected.PeakHeading_deg<10));
assert(all(selected.PeakAssist_deg<=5 & selected.PeakAssist_deg>0));
end
