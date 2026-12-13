function summary=checkHL20Runway(x,scenario,duration)
% Numerical regression gates for the two flight segments, not certification limits.
t=x.Time_s;
assert(t(1)==0 && all(diff(t)>0) && abs(t(end)-duration)<1e-6);
loadN=x{:,["LeftLoad_N","RightLoad_N","NoseLoad_N"]};
stroke=x{:,["LeftStroke_m","RightStroke_m","NoseStroke_m"]};
spin=x{:,["LeftSpin_radps","RightSpin_radps","NoseSpin_radps"]};
contact=x{:,["LeftContact","RightContact","NoseContact"]}>0;
feedback=x{:,["LeftWOW","RightWOW","NoseWOW"]}>0;
assert(isequal(feedback(2:end,:),contact(1:end-1,:)),'WOW feedback mismatch.');
assert(all(loadN>=0,'all') && all(stroke>=0,'all') && max(stroke,[],'all')<.32,'Wheel travel exceeded.');
assert(all(max(spin)>100) && min(x.Altitude_m)>1 && max(abs(x.Roll_deg))<5 && ...
    max(abs(x.Pitch_deg))<26,'Abnormal aircraft response.');
deployed=x{:,["LeftGear_deg","RightGear_deg","NoseGear_deg"]};
ground=any(contact,2);
if scenario==1
    name="Takeoff";
    roll=t>=1 & t<=2;
    assert(x.Speed_mps(1)<.01 && all(contact(roll,:),'all') && ...
        abs(mean(x.Fz_N(roll))+11739*9.81)<5000,'Initial ground equilibrium failed.');
    i=find(ground,1,'last')+1;
    assert(i<numel(t) && t(end)-t(i)>5 && x.Speed_mps(i)>80,'No sustained liftoff.');
    assert(all(deployed(1:i,:)>97,'all') && all(deployed(end,:)<1),'Premature or incomplete retraction.');
    assert(x.Altitude_m(end)>10 && x.Down_mps(end)<0 && ...
        all(x.Down_mps(t>t(end)-3)<0),'Climb not established.');
    assert(all(loadN(t>t(i)+.1,:)==0,'all') && all(abs(x.Fz_N(t>t(i)+.1))<1),'Residual contact force.');
    distance=x.Path_m(i);
else
    name="Landing";
    i=find(ground,1);
    assert(~isempty(i) && t(i)>2 && x.Altitude_m(1)>15 && ...
        x.Down_mps(i)>0 && x.Down_mps(i)<3 && x.Speed_mps(i)>80,'Approach or touchdown failed.');
    assert(all(deployed(:)>97) && ~contact(i,3) && all(any(contact(t<=t(i)+1.5,:),1)),...
        'Expected main gear first, then nose.');
    assert(all(ground(i:end)),'Loss of all contact after touchdown.');
    assert(all(x.Brake(1:i)==0) && min(x.LeftLong_N)<-1000 && min(x.RightLong_N)<-1000,...
        'Braking force missing or early brake application.');
    stopped=find(t>t(i) & x.Speed_mps<.1,1);
    assert(~isempty(stopped) && all(x.Speed_mps(t>duration-2)<.1) && ...
        all(contact(t>duration-2,:),'all'),'Rollout did not settle.');
    distance=x.Path_m(stopped)-x.Path_m(i);
end
summary=table(name,t(i),x.Speed_mps(i),x.Down_mps(i),distance,x.Altitude_m(end),...
    x.Speed_mps(end),max(stroke,[],'all'),max(loadN(:,1)),max(loadN(:,2)),max(loadN(:,3)),...
    'VariableNames',{'Case','Event_s','Speed_mps','Down_mps','GroundRun_m','EndAltitude_m',...
    'EndSpeed_mps','MaxStroke_m','LeftPeak_N','RightPeak_N','NosePeak_N'});
end
