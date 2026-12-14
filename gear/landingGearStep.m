function [next, forceBody, momentBody, wheel, appliedBrake] = landingGearStep( ...
    state, clearance, dcmBodyToNed, velocityNed, ratesBody, ...
    brake, gearDown, steering, runwaySlope, runwayHeight, runwayRate, ...
    grip, gravityNed, dt, gear)
% Three-wheel ground dynamics. Gear columns are left, right and nose.
% clearance is CG height above the runway under the CG. Positive slope is
% a rise toward north/east. runwayHeight is a per-wheel rise above the plane.
% State rows: stroke, upward wheel velocity, spin, tread force (NED),
% extension fraction and optional brake pressure fraction. Positive spin corresponds to forward rolling.
% wheel rows: tire normal load, force carried by the airframe (normal),
% stroke, spin, longitudinal and lateral forces, slip ratio, slip angle,
% tire deflection and weight on wheel.
%#codegen

assert(numel(grip)==2 || isequal(size(grip),[2 3]),'Expected shared or per-wheel grip.');
gripByWheel=reshape(grip,2,[]);
next = state;
forceNed = zeros(3, 1);
momentNed = zeros(3, 1);
wheel = zeros(10, 3);
appliedBrake = zeros(1,3);

normal = [-runwaySlope(1); -runwaySlope(2); -1];
normal = normal / norm(normal);
verticalGravity = -dot(reshape(gravityNed,3,1), normal);
angularVelocity = dcmBodyToNed * reshape(ratesBody, 3, 1);
centerVelocity = reshape(velocityNed, 3, 1);
forward = dcmBodyToNed(:, 1);
forward = forward - dot(normal, forward) * normal;
if norm(forward) < 1e-6
    forward = cross(normal, dcmBodyToNed(:, 2));
end
forward = forward / norm(forward);
right = cross(forward, normal);

command = min(max(double(gearDown), 0), 1);
% Weight-on-wheels inhibits retraction from an already deployed position.
if any(state(1, :) > 0.002 & state(7, :) > 0.98)
    command = max(command, 1);
end

for i = 1:3
    p = gear(:, i);
    wheelGrip = gripByWheel(:,min(i,size(gripByWheel,2)));
    [next(:, i), force, moment, wheel(:, i), appliedBrake(i)] = wheelStep( ...
        state(:, i), p, command, brake(i), steering(i), ...
        dcmBodyToNed, normal, forward, right, clearance - runwayHeight(i), ...
        runwayRate(i), centerVelocity, angularVelocity, wheelGrip, verticalGravity, dt);
    forceNed = forceNed + force;
    momentNed = momentNed + moment;
end

forceBody = dcmBodyToNed.' * forceNed;
momentBody = dcmBodyToNed.' * momentNed;
end

function [next, force, moment, wheel, brakeTorque] = wheelStep( ...
    state, p, command, brake, steering, rotation, n, forward, right, ...
    height, roadUpVelocity, cgVelocity, angularVelocity, grip, gravity, dt)

stroke = state(1);
wheelUpVelocity = state(2);
spin = state(3);
extension = state(7);

radius = p(7);
wheelMass = p(8);
wheelInertia = p(9);
extensionRate = min(max((command - extension) / dt, -p(25)), p(25));
nextExtension = extension + dt * extensionRate;
stowDisplacement = p(4:6);
anchor = rotation * (p(1:3) + (1 - extension) * stowDisplacement);
anchorVelocity = cgVelocity + cross(angularVelocity, anchor) ...
    - rotation * stowDisplacement * extensionRate;

% The legacy wheel positions are unloaded tread locations. Unsprung travel
% moves the wheel along the local normal while rotation and deployment move
% its unloaded location with the airframe.
strokeRate = wheelUpVelocity - dot(anchorVelocity, n);
gap = -n(3) * height + dot(n, anchor) + stroke;
deflection = max(-gap, 0);
rLoaded = max(radius - deflection, 0.65 * radius);
hub = anchor + n * (radius + stroke);
hubVelocity = anchorVelocity + n * strokeRate;
patch = hub - n * rLoaded;
steerAngle = min(max(steering, -p(26)), p(26));
longitudinal = cos(steerAngle) * forward + sin(steerAngle) * right;
lateral = cross(longitudinal, n);
speed = dot(hubVelocity, longitudinal);
sideSpeed = dot(hubVelocity, lateral);
relativeSpeed = speed - rLoaded * spin;
rollingSpeed = max(abs(speed), abs(rLoaded * spin));
slipRatio = relativeSpeed / max(rollingSpeed, 0.25);
slipAngle = atan2(sideSpeed, max(abs(speed), 0.25));

% Unilateral tire contact. The damping ramp avoids a finite damping impulse
% at zero compression. The compression rate is the inertial wheel velocity.
dampingEngagement = min(deflection / 0.005, 1);
tireLoad = max(0, p(16) * deflection ...
    - p(17) * dampingEngagement * (wheelUpVelocity + n(3) * roadUpVelocity));

% Progressive spring with separate compression and rebound damping and a
% quadratic bump stop beyond nominal travel.
compression = max(stroke, 0);
damping = p(13);
if strokeRate >= 0
    damping = p(12);
end
strutLoad = max(0, p(10) * compression + p(11) * compression^2 ...
    + damping * strokeRate + p(14) * max(compression - p(15), 0)^2);
if numel(p) >= 32 && p(30) > p(15)
    [gasForce, hydraulicForce] = hl20OleoForce(compression, strokeRate, p);
    strutLoad = max(0, gasForce + hydraulicForce ...
        + p(14)*max(compression-p(15),0)^2);
end

next = state;
next(7) = nextExtension;
if tireLoad == 0 && stroke <= 0
    % At the extension stop in free flight the wheel follows its carrier.
    next(1) = 0;
    next(2) = dot(anchorVelocity, n);
    normalToBody = 0;
else
    next(2) = wheelUpVelocity + dt * ((tireLoad - strutLoad) / wheelMass - gravity);
    next(1) = stroke + dt * (next(2) - dot(anchorVelocity, n));
    if next(1) < 0
        next(1) = 0;
        next(2) = dot(anchorVelocity, n);
    end
    % Nominal total aircraft mass already includes the wheels. Restore their
    % weight here so the static load carried by the aircraft equals tire load.
    normalToBody = strutLoad + wheelMass * gravity;
    if numel(p) >= 32 && p(30) > p(15) && stroke <= 0 && next(1) == 0
        % The extended strut can carry preload through the mechanical stop.
        % While the stop remains engaged, internal preload cancels and only
        % the external tire load is transmitted to the aircraft.
        normalToBody = tireLoad;
    end
end

% Incremental elastic tread with rolling relaxation and combined-slip
% yielding. Below the ellipse boundary it retains a static holding force.
% Projecting the state at yield prevents force windup during saturating slip.
tread = state(4:6);
trial = ([dot(tread, longitudinal); dot(tread, lateral)] ...
    - dt * [p(18) * relativeSpeed; p(19) * sideSpeed]) ...
    / (1 + dt * rollingSpeed / p(20));
combinedSlip = hypot(slipRatio, sin(slipAngle));
gripDecay = p(23) + (1 - p(23)) * exp(-(combinedSlip / p(24))^2);
limit = tireLoad * max(reshape(grip, 2, 1), 0) * gripDecay;
for direction = 1:2
    if limit(direction) <= 0
        trial(direction) = 0;
    end
end
demand = norm(trial ./ max(limit, 1e-12));
treadForce = trial / max(demand, 1);
next(4:6) = longitudinal * treadForce(1) + lateral * treadForce(2);

% Ground torque spins the wheel up. Brake and rolling-resistance torques
% oppose rotation. The bounded impulse permits holding a stopped wheel
% without integrating across zero or imposing a spurious reverse spin.
brakeRatio = min(max(brake, 0), 1);
if numel(state) >= 8 && numel(p) >= 39 && p(33) > 0 && p(22) > 0
    [brakeRatio,next(8)] = hl20AntiSkid(state(8),brakeRatio,tireLoad, ...
        speed,rLoaded*spin,dt,p);
end
brakeTorque = p(22) * brakeRatio;
rollingTorque = p(21) * tireLoad * rLoaded;
freeSpin = spin - dt * rLoaded * treadForce(1) / wheelInertia;
next(3) = sign(freeSpin) * max(abs(freeSpin) ...
    - dt * (brakeTorque + rollingTorque) / wheelInertia, 0);
force = normalToBody * n + next(4:6);
spinAcceleration = (next(3) - spin) / dt;
moment = cross(patch, force) + lateral * wheelInertia * spinAcceleration;

wheel = [tireLoad; normalToBody; stroke; spin; treadForce; ...
    slipRatio; slipAngle; deflection; double(tireLoad > p(27))];
end
