function T = Run_Constraint_Tests(outputFile,strategies)
%RUN_CONSTRAINT_TESTS Braking demand, low-speed, high-SOC and emergency matrix.
% Runs all six strategies on isolated stops plus low-speed and high-SOC cases.
if nargin < 1, outputFile = ''; end
root = fileparts(fileparts(mfilename('fullpath')));
Pbase = EV_Parameters();
Pbase.sim.dt = 0.02;
if nargin < 2 || isempty(strategies)
    rulesPSO = Pbase.fuzzy.originalRules;
    rulesGWO = Pbase.fuzzy.publishedGwoRules;
    optFile = fullfile(root,'08_Results','generated','Optimization_Results.mat');
    if isfile(optFile)
        loaded = load(optFile,'Optimization_Results');
        if isfield(loaded,'Optimization_Results')
            O = loaded.Optimization_Results;
            if isfield(O,'psoRules'), rulesPSO = O.psoRules; end
            if isfield(O,'gwoRules'), rulesGWO = O.gwoRules; end
        end
    end
    strategies = {
        struct('name','Mechanical only','type','fixed','k',0,'rules',Pbase.fuzzy.originalRules), ...
        struct('name','Conventional fixed k=0.5','type','fixed','k',0.5,'rules',Pbase.fuzzy.originalRules), ...
        struct('name','Conventional regen-first','type','fixed','k',1,'rules',Pbase.fuzzy.originalRules), ...
        Build_Fuzzy_Controller('baseline',Pbase), ...
        Build_Fuzzy_Controller('pso_optimized',Pbase,rulesPSO), ...
        Build_Fuzzy_Controller('gwo_optimized',Pbase,rulesGWO)};
end
rows = {};

for startSpeed = [10 50 100]
    for decelG = [0.1 0.3 0.6 0.8]
        cycle = stop_cycle(startSpeed,decelG,Pbase);
        rows = append_matrix(rows,'isolated_stop',startSpeed,decelG,0.70,Pbase.sim.mu,cycle,Pbase,strategies);
    end
end
% Emergency braking on dry, wet, and low-adhesion surfaces.
for mu = [0.85 0.45 0.20]
    cycle = stop_cycle(100,0.80,Pbase);
    rows = append_matrix(rows,'emergency_adhesion',100,0.80,0.70,mu,cycle,Pbase,strategies);
end
for speed = [2 3 5 10]
    cycle = stop_cycle(speed,0.30,Pbase);
    rows = append_matrix(rows,'low_speed_stop',speed,0.30,0.70,Pbase.sim.mu,cycle,Pbase,strategies);
end
for soc0 = [0.85 0.90]
    cycle = stop_cycle(50,0.30,Pbase);
    rows = append_matrix(rows,'high_SOC_stop',50,0.30,soc0,Pbase.sim.mu,cycle,Pbase,strategies);
end

T = cell2table(rows,'VariableNames',{'Scenario','StartSpeed_kmh','RequestedDecel_g', ...
    'InitialSOC','Adhesion_mu','Strategy','StoppingDistance_m','StoppingTime_s', ...
    'RecoveredEnergy_kWh','SpeedRMSE_kmh','BrakeDemandSatisfied_pct', ...
    'MaximumUnmetBrakeForce_N','InfeasibleSamples','ConstraintViolations', ...
    'ECEViolations','MotorViolations','CurrentViolations','SOCViolations', ...
    'PeakMotorTorque_Nm','PeakMotorSpeed_rpm','PeakChargeCurrent_A', ...
    'LowSpeedRegenTorque_Nm','SpeedAtBrakeStart_kmh','SOCAtBrakeStart', ...
    'ReachedRest','PeakRegenerativeMechanicalPower_W','PeakChargePower_W', ...
    'BrakeDemandWithNoAchievedForceSamples'});
if ~isempty(outputFile), writetable(T,outputFile); end
end

function rows = append_matrix(rows,scenario,startSpeed,decelG,soc0,mu,cycle,Pbase,strategies)
for k = 1:numel(strategies)
    P = Pbase;
    P.battery.SOC0 = soc0;
    P.sim.mu = mu;
    tr = EV_Simulate(cycle,P,strategies{k});
    start = find(tr.time_s >= cycle.brakeStart_s-1e-9,1);
    measured = find(tr.speed_mps(start:end) <= 1e-9,1);
    stopped = ~isempty(measured);
    if stopped
        stopIndex = start+measured-1;
        stopDistance = tr.distance_m(stopIndex)-tr.distance_m(start);
        stopTime = tr.time_s(stopIndex)-tr.time_s(start);
    else
        stopDistance = NaN;
        stopTime = NaN;
    end
    active = tr.brakeDemand_N > 10 & tr.time_s >= cycle.brakeStart_s-1e-9;
    if any(active)
        satisfied = 100*nnz(tr.brakeActual_N(active) >= tr.brakeDemand_N(active)-1)/nnz(active);
        maxUnmet = max(max(tr.brakeDemand_N(active)-tr.brakeActual_N(active),0));
    else
        satisfied = 100;
        maxUnmet = 0;
    end
    lowSamples = tr.speed_mps*3.6 < P.motor.vCutKmh-1e-6 & active;
    lowRegenTorque = max(abs(tr.motorTorque_Nm(lowSamples)),[],'omitnan');
    if isempty(lowRegenTorque) || isnan(lowRegenTorque), lowRegenTorque = 0; end
    if any(active)
        peakBrakeMotorTorque=max(abs(tr.motorTorque_Nm(active)));
        peakBrakeMotorSpeed=max(tr.motorSpeed_rpm(active));
        peakRegenShaftPower=max(abs(tr.motorTorque_Nm(active)).*tr.motorSpeed_rpm(active)*2*pi/60);
    else
        peakBrakeMotorTorque=0; peakBrakeMotorSpeed=0; peakRegenShaftPower=0;
    end
    m = tr.metrics;
    rows(end+1,:) = {scenario,startSpeed,decelG,soc0,mu,strategies{k}.name, ...
        stopDistance,stopTime,m.RecoveredEnergy_kWh, ...
        m.SpeedRMSE_kmh,satisfied,maxUnmet,m.InfeasibleSamples, ...
        m.ConstraintViolations,m.ECEViolations,m.MotorViolations, ...
        m.CurrentViolations,m.SOCViolations,peakBrakeMotorTorque, ...
        peakBrakeMotorSpeed,m.PeakChargeCurrent_A,lowRegenTorque, ...
        3.6*tr.speed_mps(start),tr.SOC(start),stopped,peakRegenShaftPower, ...
        max([0;tr.batteryPower_W]),nnz(active & tr.brakeActual_N<1)}; %#ok<AGROW>
end
end

function cycle = stop_cycle(speedKmh,decelG,P)
v0 = speedKmh/3.6;
tAccel = max(2,ceil(v0/1.5));
tHold = 2;
tBrake = v0/(decelG*P.vehicle.g);
tBrakeStart = tAccel+tHold;
tEnd = ceil((tBrakeStart+tBrake+25)/P.sim.dt)*P.sim.dt;
waypoints = [0 0; tAccel speedKmh; tBrakeStart speedKmh; ...
    tBrakeStart+tBrake 0; tEnd 0];
t = (0:P.sim.dt:tEnd)';
v = interp1(waypoints(:,1),waypoints(:,2),t,'linear');
cycle = struct('time_s',t,'speed_kmh',v,'brakeStart_s',tBrakeStart,'name', ...
    sprintf('%g km/h to stop at %g g',speedKmh,decelG));
end
