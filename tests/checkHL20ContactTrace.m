function checkHL20ContactTrace(x)
% Use consecutive solver samples. A compressed strut can support a load
% different from the tire load, including on the step it hits the stop.
dt=diff(x.Time_s);
assert(~isempty(dt) && all(dt>0 & dt<=1/1200+1e-10), ...
    'Expected full-rate simulation output, not a downsampled CSV.');
for leg=["Left","Right","Nose"]
    stroke=x.(leg+"Stroke_m");
    held=stroke(1:end-1)==0 & stroke(2:end)==0;
    residual=x.(leg+"Support_N")-x.(leg+"Load_N");
    residual=residual(1:end-1);
    assert(all(abs(residual(held))<1e-7), ...
        'HL20:StopReaction','Excess support at the %s extension stop.',leg);
end
% At loss of contact or insufficient extension the next angle can only
% return toward neutral. An existing deflection need not vanish instantly.
inactive=x.NoseContact==0 | x.NoseGear_deg<.999*98;
angle=x.NoseAssist_deg;
a=angle(1:end-1);
b=angle(2:end);
recenter=abs(b)<=abs(a)+1e-10 & a.*b>=0;
assert(all(recenter(inactive(1:end-1))), ...
    'HL20:UnloadedSteering','Nose steering grew or reversed while unavailable.');
end
