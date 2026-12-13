function [cases, checks] = hl20_cases()
%HL20_CASES Construct deterministic input histories on the source model grid.
time = (0:720)' / 120;
extended = time >= 0.25;
airborne = build_case("deploy and retract in flight", time, ...
    extended & time < 3.2, 0*time, 20+0*time, zeros(numel(time),3), ...
    [55+0*time, 0*time, 0*time]);

altitude = interp1([0 2.5 3.8 4.4 6], [4 4 1.28 1.20 1.20], time);
speed = max(0, 57 - 28*max(0, time-3.8));
down = -gradient(altitude,time);  % NED vertical velocity is positive downward.
levelAttitude = zeros(numel(time), 3);
levelVelocity = [speed, 0*time, down];
touchdown = build_case("level touchdown and braking", time, ...
    extended, double(time >= 4.25), altitude, levelAttitude, levelVelocity);
coast = build_case("level touchdown without braking", time, ...
    extended, 0*time, altitude, levelAttitude, levelVelocity);

roll = 0.10 * (1 - min(1, max(0, (time - 4.0)/0.8)));
pitch = 0.035 + 0*time;
yaw = 0.025 + 0*time;
bankedAttitude = [roll, pitch, yaw];
bankedBrake = 0.6 * double(time >= 4.1);
crosswind = build_case("banked touchdown with lateral slip", time, ...
    extended, bankedBrake, altitude, bankedAttitude, [speed, 6+0*time, down]);
noSlip = build_case("banked touchdown without lateral slip", time, ...
    extended, bankedBrake, altitude, bankedAttitude, levelVelocity);

% Exercise tire thresholds near zero speed and both velocity signs.
rolloutSpeed = interp1([0 3.8 4.4 5.0 5.3 6], [57 57 14 0 0 -6], time);
rolloutSlip = interp1([0 4.1 5.0 5.3 6], [2 2 0 0 -5], time);
rollback = build_case("low-speed rollout and rollback", time, extended, ...
    0.3 * double(time >= 4.3), altitude, levelAttitude, [rolloutSpeed, rolloutSlip, down]);

cases = [airborne, touchdown, crosswind, coast, noSlip, rollback];
checks = struct('Airborne', 1, 'Banked', 3, 'Brake', [2 4], 'Slip', [3 5]);
end

function testCase = build_case(name, time, command, brake, altitude, attitude, velocity)
count = numel(time);
dcm = zeros(3,3,count);
for k = 1:count
    % Angle2dcm uses yaw, pitch, roll and the passive ZYX rotation.
    dcm(:,:,k) = angle2dcm(attitude(k,3), attitude(k,2), attitude(k,1), 'ZYX');
end
rates = [gradient(attitude(:,1),time), gradient(attitude(:,2),time), ...
    gradient(attitude(:,3),time)];
names = ["hground", "GearDownCmd", "brake", "alt_m", "phi_theta_psi", "DCM", "Ve", "pqr"];
values = {zeros(count,1), logical(command), brake, altitude, attitude, dcm, velocity, rates};
input = Simulink.SimulationData.Dataset;
% Switch between major ticks and preserve the final input sample.
stamp = time;
stamp(2:end-1) = stamp(2:end-1) - (time(2)-time(1))/4;
for k = 1:numel(names)
    signal = timeseries(values{k}, stamp);
    signal = setinterpmethod(signal, 'zoh');
    input = input.addElement(signal, char(names(k)));
end
testCase = struct('Name', name, 'StopTime', time(end), 'Inputs', input);
end

