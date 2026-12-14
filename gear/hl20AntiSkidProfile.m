function gear = hl20AntiSkidProfile(gear,coordinated)
% Engineering assumptions. Times represent valve plus pressure response.
% The first 32 rows are reserved for geometry, tire and optional oleo data.
gear(33:39,:)=[1 1 0; .05 .05 .05; .16 .16 .16; ...
    3 3 3; 6 6 6; .10 .10 .10; .018 .018 .018];
if nargin>1 && coordinated
    % Differential pressure margin, heading (/rad), yaw rate (s/rad)
    % and lateral velocity (s/m). Runway points north.
    gear(40:43,:)=repmat([.25;2;1.2;.05],1,3);
    % Steering heading/rate/drift/pressure gains, travel, lag, slew.
    gear(44:50,:)=repmat([.35;.28;.1;.055;deg2rad(5);.05;deg2rad(20)],1,3);
    % Wheel-speed prediction horizon (s), full and zero lead speeds (m/s).
    gear(51:53,:)=repmat([.004;15;20],1,3);
end
end
