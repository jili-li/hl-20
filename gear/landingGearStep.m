function [next, forceBody, momentBody, wheel, appliedBrake, interlock] = landingGearStep( ...
    state, clearance, dcmBodyToNed, velocityNed, ratesBody, ...
    brake, gearDown, steering, runwaySlope, runwayHeight, runwayRate, ...
    grip, gravityNed, dt, gear)
% Three-wheel ground dynamics. Gear columns are left, right and nose.
% clearance is CG height above the runway under the CG. Positive slope is
% a rise toward north/east. runwayHeight is a per-wheel rise above the plane.
% State rows: stroke, upward wheel velocity, spin, tread force (NED),
% extension fraction and optional brake pressure fraction. Row 9 stores steering assist (rad). Positive spin corresponds to forward rolling.
% Row 10 stores time remaining on each contact hold (s). Row 11 column 1
% latches a rejected retract request until DOWN is selected.
% Row 12 stores east displacement, last east velocity and sample-valid flag.
% interlock: retraction inhibited, command rejected, longest hold (s).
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
% Resolve contact for all three wheels before moving any leg. The exact
% same gap drives tire compression below, including local runway height.
gap = zeros(1,3);
anchors = zeros(3,3);
for i = 1:3
    anchors(:,i) = dcmBodyToNed * (gear(1:3,i) + (1-state(7,i))*gear(4:6,i));
    gap(i) = -normal(3)*(clearance-runwayHeight(i)) ...
        + dot(normal,anchors(:,i)) + state(1,i);
end
% Ground evidence asserts immediately, including zero-load tangency and
% residual compression on rebound. A single wheel inhibits all three legs.
ground = gap<=0 | state(1,:) > .002;
holdTime = zeros(1,3);
latched = false;
if size(state,1)>=11
    holdTime = state(10,:);
    latched = state(11,1)>0;
end
holdTime(ground) = .2;
blocked = any(holdTime>0);
rejected = (latched || (blocked && any(command<state(7,:)))) && command<1;
inhibit = blocked || rejected;
interlock = [double(inhibit),double(rejected),max(holdTime)];
commands = repmat(command,1,3);
if inhibit
    % Hold each leg at its own position. Extension is always permitted.
    commands = max(commands,state(7,:));
end

% Straight rollout on a northbound runway. The differential channel only
% removes pressure authority. Per-wheel anti-skid retains release priority.
ceiling = ones(3,1);
assist=0;
trackEast = size(gear,1)>=56;
east = 0;
if trackEast
    assert(size(state,1)>=12,'Steering requires position memory.');
    % Trapezoidal integration at the CG, including the airborne approach.
    east = state(12,1) + state(12,3)*dt*(state(12,2)+centerVelocity(2))/2;
end
if size(gear,1)>=43 && size(state,1)>=8 && gear(40,1)>0
    v = dot(centerVelocity,forward);
    blend = min(1,max(0,(v-gear(36,1))/(gear(37,1)-gear(36,1))));
    heading = atan2(forward(2),forward(1));
    correction = gear(41,1)*heading + gear(42,1)*angularVelocity(3) ...
        + gear(43,1)*centerVelocity(2);
    % Right yaw or eastward drift calls for less right brake pressure.
    margin = gear(40,1);
    cap = [state(8,2)+margin+correction;state(8,1)+margin-correction];
    ceiling(1:2) = 1-blend*(1-min(1,max(0,cap)));
    if size(gear,1)>=50 && size(state,1)>=9
        % Ground track relative to body plus yaw damping, directional
        % feedback and a feedforward term for differential brake torque.
        desired = 0;
        % Brake assist and tracking share the same current contact gate.
        % A compressed strut can persist briefly after the tire unloads.
        loadN = normalLoad(max(-gap(3),0),state(2,3),normal(3),runwayRate(3),gear(:,3));
        noseReady = state(7,3)>=.999 && loadN>gear(27,3) && blend>0;
        engage = noseReady && brake(1)>0 && brake(2)>0 && state(1,3)>0;
        eastRef = 0;
        yawRef = 0;
        if trackEast
            engage = noseReady;
            eastRef = min(gear(56,1),max(-gear(56,1),gear(55,1)*(gear(54,1)-east)));
            yawRef = atan2(eastRef,max(v,gear(37,1)));
        end
        if engage
            drift=atan2(dot(centerVelocity,right),v);
            desired = blend*(drift - gear(44,1)*(heading-yawRef) ...
                - gear(45,1)*angularVelocity(3) - gear(46,1)*(centerVelocity(2)-eastRef) ...
                - gear(47,1)*(state(8,2)-state(8,1)));
        end
        target=min(gear(48,1),max(-gear(48,1),desired));
        step=(target-state(9,3))*(1-exp(-dt/gear(49,1)));
        limit=dt*gear(50,1);
        assist=state(9,3)+min(limit,max(-limit,step));
        steering(3)=steering(3)+state(9,3);
    end
end

for i = 1:3
    p = gear(:, i);
    wheelGrip = gripByWheel(:,min(i,size(gripByWheel,2)));
    [next(:, i), force, moment, wheel(:, i), appliedBrake(i)] = wheelStep( ...
        state(:, i), p, commands(i), brake(i), steering(i), ...
        dcmBodyToNed, normal, forward, right, anchors(:,i), gap(i), ...
        runwayRate(i), centerVelocity, angularVelocity, wheelGrip, verticalGravity, dt, ceiling(i));
    forceNed = forceNed + force;
    momentNed = momentNed + moment;
end

if trackEast
    next(12,:)=[east centerVelocity(2) 1];
end
if size(state,1)>=9
    next(9,3)=assist;
end
if size(state,1)>=11
    % Start timing on the first clear sample, not the last loaded sample.
    holdTime = max(0,holdTime-dt*double(~ground));
    holdTime(holdTime<1e-12) = 0;
    next(10,:) = holdTime;
    next(11,1) = double(rejected);
end
forceBody = dcmBodyToNed.' * forceNed;
momentBody = dcmBodyToNed.' * momentNed;
end

function [next, force, moment, wheel, brakeTorque] = wheelStep( ...
    state, p, command, brake, steering, rotation, n, forward, right, ...
    anchor, gap, roadUpVelocity, cgVelocity, angularVelocity, grip, gravity, dt, ceiling)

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
anchorVelocity = cgVelocity + cross(angularVelocity, anchor) ...
    - rotation * stowDisplacement * extensionRate;

% The legacy wheel positions are unloaded tread locations. Unsprung travel
% moves the wheel along the local normal while rotation and deployment move
% its unloaded location with the airframe.
strokeRate = wheelUpVelocity - dot(anchorVelocity, n);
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

tireLoad = normalLoad(deflection,wheelUpVelocity,n(3),roadUpVelocity,p);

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
    if stroke <= 0 && next(1) == 0
        % Both strut models have an extension stop. While it stays engaged,
        % its reaction cancels the internal forces, including wheel weight
        % compensation. Only the external tire load remains.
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
rollingTorque = p(21) * tireLoad * rLoaded;
if numel(state) >= 8 && numel(p) >= 39 && p(33) > 0 && p(22) > 0
    sensedSpin = spin;
    if numel(p)>=53 && p(51)>0 && speed*spin>0 && abs(speed)<p(53)
        % Predict the peripheral speed from the current contact torque and
        % held brake pressure. This feeds the controller only. The actual
        % wheel below still takes exactly one dt with the new pressure.
        lead = p(51)*min(1,(p(53)-abs(speed))/(p(53)-p(52)));
        resisting = p(22)*state(8) + rollingTorque;
        net = -rLoaded*treadForce(1) - sign(spin)*resisting;
        sensedSpin = sign(spin)*max(0,abs(spin)+sign(spin)*lead*net/wheelInertia);
    end
    [brakeRatio,next(8)] = hl20AntiSkid(state(8),brakeRatio,tireLoad, ...
        speed,rLoaded*sensedSpin,dt,p,ceiling);
end
brakeTorque = p(22) * brakeRatio;
freeSpin = spin - dt * rLoaded * treadForce(1) / wheelInertia;
next(3) = sign(freeSpin) * max(abs(freeSpin) ...
    - dt * (brakeTorque + rollingTorque) / wheelInertia, 0);
force = normalToBody * n + next(4:6);
spinAcceleration = (next(3) - spin) / dt;
moment = cross(patch, force) + lateral * wheelInertia * spinAcceleration;

wheel = [tireLoad; normalToBody; stroke; spin; treadForce; ...
    slipRatio; slipAngle; deflection; double(tireLoad > p(27))];
end

function tireLoad = normalLoad(deflection,wheelUpVelocity,normalZ,roadUpVelocity,p)
% Unilateral tire contact. The damping ramp avoids a finite damping impulse
% at zero compression. The compression rate is the inertial wheel velocity.
dampingEngagement = min(deflection / 0.005, 1);
tireLoad = max(0, p(16) * deflection ...
    - p(17) * dampingEngagement * (wheelUpVelocity + normalZ * roadUpVelocity));
end
