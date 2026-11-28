function T = Run_Sensitivity(cycle, controller, outputFile, dt)
%RUN_SENSITIVITY Evaluate loading, adhesion, SOC, grade, efficiency, and charge limits.
% Input cycle is a Load_Drive_Cycle result or Generate_Demo_Cycle result.
% Results are model sensitivity output, not physical validation.
if nargin < 1 || isempty(cycle), cycle = Generate_Demo_Cycle(); end
if nargin < 2 || isempty(controller)
    P0 = EV_Parameters();
    controller = Build_Fuzzy_Controller('baseline',P0);
end
if nargin < 3 || isempty(outputFile), outputFile = ''; end
if nargin < 4 || isempty(dt), dt = 0.1; end
Pbase = EV_Parameters();
Pbase.sim.dt = dt;
rows = {};
for m = [1750 1950 2150]
    P = Pbase; P.vehicle.m = m;
    rows(end+1,:) = run_case('mass_kg',m,cycle,controller,P); %#ok<AGROW>
end
for mu = [0.85 0.45 0.20]
    P = Pbase; P.sim.mu = mu;
    rows(end+1,:) = run_case('adhesion_mu',mu,cycle,controller,P); %#ok<AGROW>
end
for soc0 = [0.30 0.40 0.50 0.70 0.85 0.90]
    P = Pbase; P.battery.SOC0 = soc0;
    rows(end+1,:) = run_case('initial_SOC',soc0,cycle,controller,P); %#ok<AGROW>
end
for gradePct = [-10 -5 0 5 10]
    P = Pbase; P.vehicle.gradeRad = atan(gradePct/100);
    rows(end+1,:) = run_case('grade_pct',gradePct,cycle,controller,P); %#ok<AGROW>
end
for eta = [0.85 0.90 0.95]
    P = Pbase; P.motor.eta = eta; P.motor.useEfficiencyMap = false;
    rows(end+1,:) = run_case('motor_efficiency',eta,cycle,controller,P); %#ok<AGROW>
end
for pLimit = [30e3 45e3 60e3]
    P = Pbase; P.battery.PchargeMax = pLimit;
    rows(end+1,:) = run_case('charge_limit_kW',pLimit/1000,cycle,controller,P); %#ok<AGROW>
end
T = cell2table(rows,'VariableNames',{'Scenario','Value','RecoveredEnergy_kWh', ...
    'FinalSOC_pct','WhPerKm','SpeedRMSE_kmh','JerkRMS_mPerS3', ...
    'StoppingDistance_m','StoppingTime_s','InfeasibleSamples', ...
    'ConstraintViolations','ECEViolations','MotorViolations', ...
    'CurrentViolations','SOCViolations','PeakMotorTorque_Nm', ...
    'PeakMotorSpeed_rpm','PeakChargeCurrent_A'});
if ~isempty(outputFile)
    writetable(T,outputFile);
end
end

function row = run_case(category,value,cycle,controller,P)
tr = EV_Simulate(cycle,P,controller);
m = tr.metrics;
row = {category,value,m.RecoveredEnergy_kWh,m.FinalSOC_pct, ...
    m.EnergyConsumption_WhPerKm,m.SpeedRMSE_kmh,m.JerkRMS_mPerS3, ...
    m.StoppingDistance_m,m.StoppingTime_s,m.InfeasibleSamples, ...
    m.ConstraintViolations,m.ECEViolations,m.MotorViolations, ...
    m.CurrentViolations,m.SOCViolations,max(abs(tr.motorTorque_Nm)), ...
    max(tr.motorSpeed_rpm),m.PeakChargeCurrent_A};
end
