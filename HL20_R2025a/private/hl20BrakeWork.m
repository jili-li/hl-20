function trace = hl20BrakeWork(trace, gear)
% Recover energy removed by the wheel's brake and rolling impulses.
% The wheel integrator applies the ground torque before the two resisting
% torques. Share the actual kinetic-energy decrement in the torque ratio.
% This is wheel mechanical work. Brake temperature requires a thermal model.
dt=diff(trace.Time_s);
for j=1:3
    names=["Left","Right","Nose"];
    prefix=names(j);
    radius=max(gear(7,j)-trace.(prefix+"Tire_m"),.65*gear(7,j));
    spin=trace.(prefix+"Spin_radps");
    force=trace.(prefix+"Long_N");
    normal=trace.(prefix+"Load_N");
    inertia=gear(9,j);
    command=trace.Brake;
    if j==3,command(:)=0;end
    brakeTorque=gear(22,j)*min(max(command,0),1);
    torqueName=prefix+"BrakeTorque_Nm";
    if ismember(torqueName,trace.Properties.VariableNames)
        brakeTorque=trace.(torqueName);
    end
    rollingTorque=gear(21,j)*normal.*radius;
    torque=brakeTorque+rollingTorque;
    free=spin(1:end-1)-dt.*radius(1:end-1).*force(1:end-1)/inertia;
    predicted=sign(free).*max(abs(free)-dt.*torque(1:end-1)/inertia,0);
    assert(max(abs(predicted-spin(2:end)))<1e-6,'Brake energy reconstruction disagrees with the wheel integrator.');
    work=max(0,inertia/2*(free.^2-predicted.^2));
    fraction=brakeTorque(1:end-1)./max(torque(1:end-1),eps);
    trace.(prefix+"BrakeEnergy_J")=[0;cumsum(work.*fraction)];
    trace.(prefix+"RollingEnergy_J")=[0;cumsum(work.*(1-fraction))];
end
end
