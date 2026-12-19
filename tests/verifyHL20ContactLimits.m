function [stops,assist]=verifyHL20ContactLimits()
% Check stop reactions independently of the strut law and exercise assist
% engagement with current tire load, including a residual compressed strut.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root,'gear'));
[base,initial]=hl20GearParameters();
stops=table;
assist=table;
for hz=[1200 2400 4800]
    for oleo=[false true]
        gear=base;
        if oleo,gear=hl20OleoProfile(base);end
        for depth=[0 .01 .1 .25]
            [x,F,M,w]=trial(initial,gear,1/hz,1.4-depth/1000,0,0);
            expected=gear(16,:)*depth/1000;
            assert(all(x(1:2,:)==0,'all'),'Wheel left the extension stop.');
            assert(max(abs(w(1,:)-expected))<1e-7);
            assert(max(abs(w(2,:)-expected))<1e-7,'Spurious support at the stop.');
            assert(norm(F-[0;0;-sum(expected)])<1e-7);
            pitch=dot(gear(1,:),expected);
            assert(norm(M-[0;pitch;0])<1e-7,'Incorrect pitch moment at the stop.');
            stops=[stops;table(hz,oleo,depth,sum(w(1,:)),sum(w(2,:)),M(2), ...
                'VariableNames',{'Hz','Oleo','Depth_mm','Tire_N','Support_N','Pitch_Nm'})]; %#ok<AGROW>
        end
        % The stop must release under sufficient load. With zero initial
        % velocity and stroke, the strut transmits only preload and weight.
        [x,~,~,w]=trial(initial,gear,1/hz,1.38,0,0);
        support=gear(8,:)*9.81;
        if oleo,support=support+gear(28,:);end
        assert(all(x(1,:)>0) && all(w(1,:)>w(2,:)));
        assert(max(abs(w(2,:)-support))<1e-7);
        assert(max(abs(w(1,:)-w(2,:)-gear(8,:).*x(2,:)*hz))<1e-7);
    end
    gear=hl20AntiSkidProfile(hl20OleoProfile(base),true);
    for name=["air","rebound","light","partial","slow","loaded","noBrake"]
        state=initial;
        state(1,:)=.1;
        h=1.28;
        v=50;
        brake=.5;
        switch name
            case "air", h=2;
            case "rebound", state(2,3)=15;
            case "light", h=1.3-.00005;
            case "partial", state(7,3)=.99;
            case "slow", v=3;
            case "noBrake", brake=0;
        end
        [x,~,~,w]=trial(state,gear,1/hz,h,v,brake);
        assert(w(10,3)==ismember(name,["partial","slow","loaded","noBrake"]));
        if name=="loaded"
            assert(abs(x(9,3)+gear(50,1)/hz)<1e-12);
        else
            assert(x(9,3)==0,'Brake assist issued an invalid command.');
            % Choose an existing angle with the same sign as the drift
            % correction. Disengagement must slew back toward neutral.
            state(9,3)=deg2rad(-2);
            reset=trial(state,gear,1/hz,h,v,brake);
            assert(abs(reset(9,3)-state(9,3)-gear(50,1)/hz)<1e-12);
        end
        assist=[assist;table(hz,name,w(1,3),state(7,3),rad2deg(x(9,3)),...
            'VariableNames',{'Hz','Case','Load_N','Extension','NextAngle_deg'})]; %#ok<AGROW>
    end
end
disp('PASS extension stop, compression release and brake steering gates.');
end

function [x,F,M,w]=trial(state,gear,dt,h,v,brake)
z=zeros(3,1);
[x,F,M,w]=landingGearStep(state,h,eye(3),[v;double(v>0);0],z,[brake;brake;0],...
    1,z,zeros(2,1),z,z,[.78;.72],[0;0;9.81],dt,gear);
end
