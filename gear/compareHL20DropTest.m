function result=compareHL20DropTest(measured,simulated,threshold,limits)
%COMPAREHL20DROPTEST Compare independent drop traces in SI units.
% The traces must span the complete impact and share the intended analysis
% window. Align once at upward load threshold; no force scaling or time warping.
arguments
    measured table
    simulated table
    threshold (1,1) double {mustBeFinite,mustBePositive}
    limits (1,1) struct
end
actual=prepare(measured,threshold);
model=prepare(simulated,threshold);
% Retain both sets of knots. A narrow simulated peak can fall between
% measured samples and would disappear on a measured-only grid.
roundoff=16*eps(max([1,abs(actual.contact),abs(model.contact),actual.time(end)]));
assert(model.time(end)+roundoff>=actual.time(end),'HL20:ShortTrace', ...
    'Simulation does not cover the full measured window.');
model.time(end)=max(model.time(end),actual.time(end));
t=union(actual.time,model.time(model.time<actual.time(end)));
loadFit=interp1(model.time,model.load,t,'linear');
strokeFit=interp1(model.time,model.stroke,t,'linear');
actual.load=interp1(actual.time,actual.load,t,'linear');
actual.stroke=interp1(actual.time,actual.stroke,t,'linear');
actual.time=t;
[actualPeak,kActual]=max(actual.load);
[modelPeak,kModel]=max(loadFit);
strokePeak=max(actual.stroke);
impulse=trapz(actual.time,actual.load);
assert(strokePeak>0 && impulse>0 && actualPeak>0,'Missing measured compression or impulse.');
metrics=["PeakLoadRelative";"PeakStrokeRelative";"ImpulseRelative"; ...
    "PeakTimingSeconds";"LoadNRMSE";"StrokeNRMSE"];
error=[abs(modelPeak/actualPeak-1); abs(max(strokeFit)/strokePeak-1); ...
    abs(trapz(actual.time,loadFit)/impulse-1); ...
    abs(actual.time(kModel)-actual.time(kActual)); ...
    timeRms(t,loadFit-actual.load)/actualPeak; ...
    timeRms(t,strokeFit-actual.stroke)/strokePeak];
tolerance=zeros(size(error));
for j=1:numel(metrics)
    tolerance(j)=limits.(metrics(j));
end
assert(all(isfinite(tolerance)&tolerance>0),'Specify finite positive acceptance limits.');
result.ContactTimeMeasured_s=actual.contact;
result.ContactTimeSimulated_s=model.contact;
result.Metrics=table(metrics,error,tolerance,error<=tolerance, ...
    'VariableNames',{'Metric','Error','Limit','Pass'});
result.Pass=all(result.Metrics.Pass);
result.Aligned=table(actual.time,actual.load,loadFit,actual.stroke,strokeFit, ...
    'VariableNames',{'TimeFromContact_s','MeasuredLoad_N','SimulatedLoad_N', ...
    'MeasuredStroke_m','SimulatedStroke_m'});
end

function prepared=prepare(data,threshold)
x=data{:,["Time_s","Load_N","Stroke_m"]};
assert(size(x,1)>=3 && all(isfinite(x),'all') && all(diff(x(:,1))>0), ...
    'HL20:InvalidSamples','Use finite samples and strictly increasing timestamps.');
assert(x(1,2)<threshold,'The record must start before contact.');
i=find(x(:,2)>=threshold,1);
assert(~isempty(i) && i<size(x,1),'Load does not cross the threshold with samples after contact.');
contact=x(i-1,1)+(x(i,1)-x(i-1,1))*(threshold-x(i-1,2))/(x(i,2)-x(i-1,2));
fraction=(contact-x(i-1,1))/(x(i,1)-x(i-1,1));
strokeAtContact=x(i-1,3)+fraction*(x(i,3)-x(i-1,3));
if x(i,1)==contact,i=i+1;end
prepared.time=[0;x(i:end,1)-contact];
prepared.load=[threshold;x(i:end,2)];
prepared.stroke=[strokeAtContact;x(i:end,3)];
prepared.contact=contact;
end

function value=timeRms(t,e)
% Exact integral of the squared piecewise-linear residual.
a=e(1:end-1);
b=e(2:end);
value=sqrt(sum(diff(t).*(a.^2+a.*b+b.^2))/(3*(t(end)-t(1))));
end
