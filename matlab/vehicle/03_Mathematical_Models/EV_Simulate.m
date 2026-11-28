function trace = EV_Simulate(cycle, P, controller)
%EV_SIMULATE Forward-facing EV, brake blending, motor map, and battery model.
% MATLAB simulation and Simulink use the same EV_Step discrete kernel.
dt = P.sim.dt;
if strcmpi(controller.type,'fuzzy')
    controller = Prepare_Fuzzy_Controller(controller,P);
end
t = (0:dt:cycle.time_s(end))';
if t(end) < cycle.time_s(end)-1e-10
    t(end+1,1) = cycle.time_s(end);
end
vRef = interp1(cycle.time_s,cycle.speed_kmh/3.6,t,'linear','extrap');
n = numel(t);

v = zeros(n,1); a = zeros(n,1); distance = zeros(n,1); soc = zeros(n,1);
motorTorque = zeros(n,1); motorRpm = zeros(n,1); regenForce = zeros(n,1);
frontMech = zeros(n,1); rearMech = zeros(n,1); brakeDemand = zeros(n,1);
brakeActual = zeros(n,1); tractionForce = zeros(n,1); currentA = zeros(n,1);
batteryPower = zeros(n,1); regenPower = zeros(n,1); brakeIntensity = zeros(n,1);
infeasible = false(n,1); eceViolation = false(n,1); motorViolation = false(n,1);
currentViolation = false(n,1); socViolation = false(n,1);
soc(1) = P.battery.SOC0;
previousTorque = 0;
integralError = 0;

for q = 1:n-1
    state = struct('speed_mps',v(q),'SOC',soc(q), ...
        'previousMotorTorque_Nm',previousTorque,'driverIntegral',integralError);
    s = EV_Step(vRef(q),state,P,controller,dt);
    a(q) = s.acceleration_mps2;
    v(q+1) = s.nextSpeed_mps;
    distance(q+1) = distance(q)+0.5*(v(q)+v(q+1))*dt;
    soc(q+1) = s.nextSOC;
    motorTorque(q) = s.motorTorque_Nm;
    motorRpm(q) = s.motorSpeed_rpm;
    regenForce(q) = s.regenForce_N;
    frontMech(q) = s.frontMechanicalForce_N;
    rearMech(q) = s.rearMechanicalForce_N;
    brakeDemand(q) = s.brakeDemand_N;
    brakeActual(q) = s.brakeActual_N;
    tractionForce(q) = s.tractionForce_N;
    currentA(q) = s.batteryCurrent_A;
    batteryPower(q) = s.batteryPower_W;
    regenPower(q) = s.regenPower_W;
    brakeIntensity(q) = s.brakeIntensity;
    infeasible(q) = s.infeasible;
    eceViolation(q) = s.eceViolation;
    motorViolation(q) = s.motorViolation;
    currentViolation(q) = s.currentViolation;
    socViolation(q) = s.socViolation;
    previousTorque = s.nextMotorTorque_Nm;
    integralError = s.nextDriverIntegral;
end

if n > 1
    a(n) = a(n-1); motorTorque(n) = motorTorque(n-1);
    motorRpm(n) = motorRpm(n-1); regenForce(n) = regenForce(n-1);
    frontMech(n) = frontMech(n-1); rearMech(n) = rearMech(n-1);
    brakeDemand(n) = brakeDemand(n-1); brakeActual(n) = brakeActual(n-1);
    tractionForce(n) = tractionForce(n-1); currentA(n) = currentA(n-1);
    batteryPower(n) = batteryPower(n-1); regenPower(n) = regenPower(n-1);
    brakeIntensity(n) = brakeIntensity(n-1);
end

cumRegenKWh = cumtrapz(t,regenPower)/3.6e6;
wheelBrakePower = brakeActual.*v;
wheelBrakeEnergyKWh = trapz(t,wheelBrakePower)/3.6e6;
chargeTerminalKWh = trapz(t,max(batteryPower,0))/3.6e6;
storedEnergyKWh = chargeTerminalKWh*P.battery.etaCharge;
dischargedEnergyKWh = trapz(t,max(-batteryPower,0))/3.6e6;
recoveredEnergyKWh = trapz(t,regenPower)/3.6e6;
netBatteryKWh = dischargedEnergyKWh-chargeTerminalKWh;
tractionWheelKWh = trapz(t,tractionForce.*v)/3.6e6;
tractionDcKWh = dischargedEnergyKWh;
regenWheelKWh = trapz(t,regenForce.*v)/3.6e6;
powertrainLossKWh = max(tractionDcKWh-tractionWheelKWh,0) + ...
    max(regenWheelKWh-recoveredEnergyKWh,0);
speedErrorKmh = (vRef-v)*3.6;
jerk = [0;diff(a)/dt];
torqueVariation = [0;abs(diff(motorTorque))];
distanceKm = distance(end)/1000;
if distanceKm > 0
    whPerKm = 1000*netBatteryKWh/distanceKm;
else
    whPerKm = NaN;
end
[stopDistance,stopTime,stopEvents] = stopping_metrics(vRef,v,distance,t);
allViolations = nnz(eceViolation | motorViolation | currentViolation | socViolation);
metrics = struct( ...
    'RecoveredEnergy_kWh',recoveredEnergyKWh, ...
    'StoredEnergy_kWh',storedEnergyKWh, ...
    'GrossDischargedEnergy_kWh',dischargedEnergyKWh, ...
    'NetBatteryEnergy_kWh',netBatteryKWh, ...
    'EnergyConsumption_WhPerKm',whPerKm, ...
    'FinalSOC_pct',100*soc(end), ...
    'RecoveryEfficiency_pct',100*storedEnergyKWh/max(wheelBrakeEnergyKWh,eps), ...
    'MechanicalBrakeEnergy_kWh',trapz(t,(frontMech+rearMech).*v)/3.6e6, ...
    'StoppingDistance_m',stopDistance, ...
    'StoppingTime_s',stopTime, ...
    'StoppingEvents',stopEvents, ...
    'SpeedRMSE_kmh',sqrt(mean(speedErrorKmh.^2)), ...
    'BrakeForceError_N',mean(abs(brakeDemand-brakeActual)), ...
    'MotorTorqueVariation_Nm',mean(torqueVariation), ...
    'JerkRMS_mPerS3',sqrt(mean(jerk.^2)), ...
    'PeakChargeCurrent_A',max(currentA), ...
    'ConstraintViolations',allViolations, ...
    'InfeasibleSamples',nnz(infeasible), ...
    'ECEViolations',nnz(eceViolation), ...
    'MotorViolations',nnz(motorViolation), ...
    'CurrentViolations',nnz(currentViolation), ...
    'SOCViolations',nnz(socViolation), ...
    'PowertrainLoss_kWh',powertrainLossKWh, ...
    'Distance_km',distanceKm);

trace = struct('time_s',t,'referenceSpeed_mps',vRef,'speed_mps',v, ...
    'acceleration_mps2',a,'distance_m',distance,'SOC',soc, ...
    'motorTorque_Nm',motorTorque,'motorSpeed_rpm',motorRpm, ...
    'regenerativeWheelTorque_Nm',regenForce*P.vehicle.rw, ...
    'frontFrictionTorque_Nm',frontMech*P.vehicle.rw, ...
    'rearFrictionTorque_Nm',rearMech*P.vehicle.rw, ...
    'regenForce_N',regenForce,'frontMechanicalForce_N',frontMech, ...
    'rearMechanicalForce_N',rearMech,'brakeDemand_N',brakeDemand, ...
    'brakeActual_N',brakeActual,'tractionForce_N',tractionForce, ...
    'batteryCurrent_A',currentA,'batteryPower_W',batteryPower, ...
    'regenPower_W',regenPower,'cumulativeRegenEnergy_kWh',cumRegenKWh, ...
    'brakeIntensity',brakeIntensity,'infeasible',infeasible, ...
    'eceViolation',eceViolation,'motorViolation',motorViolation, ...
    'currentViolation',currentViolation,'socViolation',socViolation, ...
    'metrics',metrics,'controller',controller);
end

function [meanDistance,meanTime,nEvents] = stopping_metrics(vRef,v,distance,t)
events = find(vRef(2:end) <= 0.5 & vRef(1:end-1) > 0.5)+1;
% A cycle with several stops cannot yield an unambiguous isolated-stop
% distance from this simple threshold pairing: tracking lag can pair a
% reference stop with the following stop. Report stop metrics only for an
% isolated profile (one reference stop). Cycle-wide stopping performance is
% assessed separately by Run_Constraint_Tests on explicit stop profiles.
if numel(events) ~= 1
    meanDistance = NaN;
    meanTime = NaN;
    nEvents = 0;
    return
end
distances = nan(numel(events),1);
times = nan(numel(events),1);
for i = 1:numel(events)
    if i == 1
        regionStart = 1;
    else
        regionStart = events(i-1)+1;
        movingOffset = find(vRef(regionStart:events(i)) > 0.5,1,'first');
        if ~isempty(movingOffset)
            regionStart = regionStart+movingOffset-1;
        end
    end
    refDecel = diff(vRef(regionStart:events(i)))./diff(t(regionStart:events(i)));
    startOffset = find(refDecel < -0.01,1,'first');
    if isempty(startOffset)
        continue
    end
    startIndex = regionStart+startOffset-1;
    segmentEnd = numel(t);
    if i < numel(events)
        segmentEnd = events(i+1);
    end
    moveOffset = find(vRef(events(i):segmentEnd) > 0.5,1,'first');
    if ~isempty(moveOffset)
        searchEnd = events(i)+moveOffset-2;
    else
        searchEnd = segmentEnd;
    end
    if searchEnd < startIndex
        continue
    end
    stopOffset = find(v(startIndex:searchEnd) <= 0.5,1,'first');
    if isempty(stopOffset)
        continue
    end
    stopIndex = startIndex+stopOffset-1;
    distances(i) = max(0,distance(stopIndex)-distance(startIndex));
    times(i) = t(stopIndex)-t(startIndex);
end
nEvents = nnz(isfinite(distances));
meanDistance = mean(distances,'omitnan');
meanTime = mean(times,'omitnan');
if isempty(distances) || all(~isfinite(distances))
    meanDistance = NaN;
    meanTime = NaN;
end
end
