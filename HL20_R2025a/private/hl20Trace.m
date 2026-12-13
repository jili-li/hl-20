function trace=hl20Trace(out)
% Preserve every integration sample, including short contact transitions.
t=out.flight.Time;
f=rows(out.flight,t,16);
w=rows(out.wheels,t,30);
r=rows(out.reaction,t,6);
pos=rows(out.extension,t,3);
speed=hypot(f(:,2),f(:,3));
distance=cumtrapz(t,speed);
east=cumtrapz(t,f(:,3));
trace=table(t,distance,east,speed,'VariableNames',{'Time_s','Path_m','East_m','Speed_mps'});
trace=[trace array2table(f,'VariableNames',{'Altitude_m','North_mps','East_mps',...
    'Down_mps','Roll_deg','Pitch_deg','Yaw_deg','P_dps','Q_dps','R_dps',...
    'LeftWOW','RightWOW','NoseWOW','Elevator_deg','Throttle','Brake'})];
trace=[trace array2table(r,'VariableNames',{'Fx_N','Fy_N','Fz_N','Mx_Nm','My_Nm','Mz_Nm'})];
for j=1:3
    prefix=["Left" "Right" "Nose"];
    trace=[trace array2table([w(:,10*(j-1)+(1:10)) pos(:,j)],...
      'VariableNames',prefix(j)+["Load_N","Support_N","Stroke_m","Spin_radps",...
      "Long_N","Side_N","Slip","Angle_rad","Tire_m","Contact","Gear_deg"])];
end
gap=rows(out.clearance,t,3);
assert(all(gap>=0,'all'),'Negative wheel clearance.');
loaded=trace{:,["LeftContact","RightContact","NoseContact"]}>0;
assert(all(gap(loaded)<1e-7),'Load reported above runway.');
trace=[trace array2table(gap,'VariableNames',{'LeftGap_m','RightGap_m','NoseGap_m'})];
end

function a=rows(series,t,n)
assert(isequal(series.Time,t),'Time grids differ.');
if series.IsTimeFirst
    a=reshape(series.Data,numel(t),n);
else
    a=reshape(series.Data,n,numel(t)).';
end
assert(all(isfinite(a),'all'),'Nonfinite data in simulation.');
end
