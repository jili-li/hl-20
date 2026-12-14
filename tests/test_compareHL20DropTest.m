function tests=test_compareHL20DropTest
tests=functiontests(localfunctions);
end

function setupOnce(testCase)
p=fullfile(fileparts(fileparts(mfilename('fullpath'))),'gear');
addpath(p);
testCase.addTeardown(@()rmpath(p));
end

function testIndependentTiming(testCase)
measured=trace();
simulated=measured;
simulated.Time_s=simulated.Time_s+2;
simulated(end+1,:)={simulated.Time_s(end)+.01,0,0};
result=compareHL20DropTest(measured,simulated,1000,bounds());
verifyTrue(testCase,result.Pass);
verifyEqual(testCase,result.ContactTimeSimulated_s-result.ContactTimeMeasured_s,2,'AbsTol',1e-12);
end

function testIncorrectLoad(testCase)
measured=trace();
simulated=measured;
simulated.Load_N=1.25*simulated.Load_N;
simulated(end+1,:)={simulated.Time_s(end)+.01,0,0};
result=compareHL20DropTest(measured,simulated,1000,bounds());
verifyFalse(testCase,result.Pass);
verifyEqual(testCase,result.Metrics.Error(1),.25,"AbsTol",1e-12);
end

function testTrace=trace()
testTrace=table((0:.01:.08)',[0;0;1000;2e4;3e4;2e4;500;0;0],...
    [0;0;.001;.01;.03;.01;.005;0;0],'VariableNames',{'Time_s','Load_N','Stroke_m'});
end

function spec=bounds()
spec=struct('PeakLoadRelative',.05,'PeakStrokeRelative',.05,'ImpulseRelative',.05,...
    'PeakTimingSeconds',.005,'LoadNRMSE',.05,'StrokeNRMSE',.05);
end

function testNarrowPeak(testCase)
data=trace();
extra=data(5,:);
extra.Time_s=.045;
extra.Load_N=6e4;
result=compareHL20DropTest(data,[data(1:5,:);extra;data(6:end,:)],1000,bounds());
verifyFalse(testCase,result.Pass);
verifyEqual(testCase,result.Metrics.Error(1),1,'AbsTol',1e-12);
end

function testCoverage(testCase)
data=trace();
verifyError(testCase,@()compareHL20DropTest(data,data(1:end-1,:),1000,bounds()),'HL20:ShortTrace');
bad=data;
bad.Load_N(4)=NaN;
verifyError(testCase,@()compareHL20DropTest(data,bad,1000,bounds()),'HL20:InvalidSamples');
end
