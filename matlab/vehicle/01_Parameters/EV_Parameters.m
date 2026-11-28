function P = EV_Parameters()
%EV_PARAMETERS Li et al. (2026) vehicle with proposed engineering defaults.
% Source status for every value is recorded in 10_Documentation/Parameter_Database.csv.

P.vehicle.m = 1750;
P.vehicle.rw = 0.32;
P.vehicle.L = 2.756;
P.vehicle.b = 1.675;
P.vehicle.a = P.vehicle.L - P.vehicle.b;
P.vehicle.h = 0.544;
P.vehicle.Cd = 0.29;
P.vehicle.Af = 2.30;
P.vehicle.ig = 8.0;
P.vehicle.g = 9.81;
P.vehicle.rho = 1.225;
P.vehicle.Crr = 0.012;
P.vehicle.delta = 1.05;
P.vehicle.etaGear = 0.97;
P.vehicle.gradeRad = 0;

P.motor.Pmax = 160e3;
P.motor.Tmax = 320;
P.motor.nBase = 60 * P.motor.Pmax / (2*pi*P.motor.Tmax);
P.motor.nMax = 12000;
P.motor.TregenMax = 160;
P.motor.PregenMax = 80e3;
P.motor.eta = 0.90;          % Fallback only; map use is the default.
P.motor.useEfficiencyMap = true;
P.motor.etaMapSource = 'Visually digitized contours from Li et al. (2026), Figure 2, PDF p. 4; approximate, not raw test data.';
P.motor.etaInverter = 0.97;  % Assumed; not reported in the supplied papers.
P.motor.tau = 0.02;
P.motor.vCutKmh = 5;
P.motor.vFullKmh = 10;

P.battery.QAh = 90;
P.battery.V = 400;
P.battery.EkWh = P.battery.QAh * P.battery.V / 1000;
P.battery.SOC0 = 0.70;
P.battery.SOCmin = 0.30;
P.battery.SOCmax = 0.90;
P.battery.SOCtaper = 0.80;
P.battery.etaCharge = 0.95;
P.battery.etaDischarge = 0.95;
P.battery.R = 0.08;
P.battery.IchargeMax = 150;
P.battery.IdischargeMax = 450;
P.battery.PchargeMax = 60e3;
P.battery.T = 25;
P.battery.Paux = 500;

P.road.muDry = 0.85;
P.road.muWet = 0.45;
P.road.muLow = 0.20;
P.driver.Kp = 2.0;
P.driver.Ki = 0.5;
P.driver.maxAccel = 3.0;
P.driver.maxDecel = 8.0;
P.sim.dt = 0.01;
P.sim.mu = P.road.muDry;

P.fuzzy.zMF = {
    struct('type','trapmf','p',[0 0 0.14 0.25]); ...
    struct('type','trimf','p',[0.15 0.25 0.35]); ...
    struct('type','trimf','p',[0.30 0.40 0.50]); ...
    struct('type','trimf','p',[0.45 0.55 0.65]); ...
    struct('type','trapmf','p',[0.55 0.65 0.70 0.70])};
P.fuzzy.socMF = {
    struct('type','trapmf','p',[0.30 0.30 0.38 0.45]); ...
    struct('type','trimf','p',[0.38 0.46 0.55]); ...
    struct('type','trimf','p',[0.50 0.60 0.70]); ...
    struct('type','trimf','p',[0.65 0.75 0.85]); ...
    struct('type','trapmf','p',[0.80 0.85 0.90 0.90])};
P.fuzzy.kMF = {
    struct('type','trapmf','p',[0 0 0.15 0.25]); ...
    struct('type','trimf','p',[0.15 0.25 0.40]); ...
    struct('type','trimf','p',[0.30 0.45 0.60]); ...
    struct('type','trimf','p',[0.55 0.70 0.85]); ...
    struct('type','trapmf','p',[0.75 0.85 1 1])};

% Rows: braking intensity VL..VH. Columns: SOC VL..VH. Values: output VL=1..VH=5.
P.fuzzy.originalRules = [4 4 4 3 2; ...
                         4 4 3 3 2; ...
                         3 3 3 2 1; ...
                         2 2 2 1 1; ...
                         1 1 1 1 1];
P.fuzzy.publishedGwoRules = [5 5 4 3 2; ...
                             5 4 4 3 2; ...
                             4 4 3 2 1; ...
                             3 3 2 1 1; ...
                             1 1 1 1 1];

% Proposed normalized objective weights and fixed scales.
P.objective.weights = [0.50 0.25 0.15 0.10];
P.objective.energyScaleKWh = 0.25;
P.objective.speedScaleKmh = 1.0;
P.objective.jerkScale = 2.0;
P.objective.lossScaleKWh = 0.05;
P.objective.infeasibilityPenalty = 20;
P.objective.violationPenalty = 1000;
end
