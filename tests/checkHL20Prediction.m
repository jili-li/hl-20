function delta=checkHL20Prediction(current,previous)
% Compare matched coordinated landings. The reference is the same
% controller before wheel-speed prediction, not independent braking.
checkHL20Directional(current);
active=current(current.Coordinated==1,:);
assert(height(previous)==height(active) && all(previous.Coordinated==1));
delta=table;
for i=1:height(active)
    a=active(i,:);
    ref=previous(string(previous.Surface)==string(a.Surface) & abs(previous.Step_s-a.Step_s)<1e-10,:);
    assert(height(ref)==1 && ref.Settled && ref.Lock_s==0);
    dPath=a.Path_m-ref.Path_m;
    dOffset=a.PeakOffset_m-ref.PeakOffset_m;
    assert(abs(dPath)<.01*ref.Path_m && dOffset<.1);
    if string(a.Surface)~="dry"
        assert(a.PeakBrakingMz_Nm<=1.01*ref.PeakBrakingMz_Nm);
        assert(a.RmsMz6to10_Nm<.5*ref.RmsMz6to10_Nm, ...
            'HL20:YawApproach','Yaw RMS reduction below 50 percent.');
        assert(a.RmsMz3to6_Nm<=ref.RmsMz3to6_Nm, ...
            'HL20:YawHandover','Oscillation increased in the low-speed handover.');
    end
    delta=[delta;table(string(a.Surface),a.Step_s,dPath,dOffset, ...
        ref.PeakBrakingMz_Nm,a.PeakBrakingMz_Nm,ref.RmsMz6to10_Nm,a.RmsMz6to10_Nm,...
        ref.RmsMz3to6_Nm,a.RmsMz3to6_Nm,'VariableNames',{'Surface','Step_s',...
        'PathChange_m','OffsetChange_m','PreviousPeak_Nm','CurrentPeak_Nm',...
        'PreviousRms6to10_Nm','CurrentRms6to10_Nm','PreviousRms3to6_Nm','CurrentRms3to6_Nm'})]; %#ok<AGROW>
end
end
