function audit = Run_Optimizer_Result_Integrity(outputDir,runWiringProbe)
%RUN_OPTIMIZER_RESULT_INTEGRITY Reconcile trained rules, histories and energy traces.
% Reads saved research evidence and never reruns the long searches or cycles.
% An optional short Simulink experiment verifies that optimizer slots 5 and
% 6 accept different rules, even though the real optimized matrices coincide.
root = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(root));
if nargin<1 || isempty(outputDir), outputDir = fullfile(root,'08_Results','generated'); end
if nargin<2, runWiringProbe = true; end
trained = load(fullfile(outputDir,'Optimization_Results.mat'),'Optimization_Results');
O = trained.Optimization_Results;
assert(strcmp(O.objectiveVersion,'ECE-scaled-v2'),'Corrected research optimization is required.');
training = load(fullfile(outputDir,'Simulation_Results.mat'),'P','cycle','results');
heldout = load(fullfile(outputDir,'Heldout_Cycle_Results.mat'),'P','suite');
P = training.P;

[audit.seeds,audit.ruleCells,audit.history] = check_runs(outputDir,O,P);
[audit.wiring,audit.probe] = check_wiring(root,outputDir,O,training,runWiringProbe);
audit.centroid = check_centroid(P,O);
[audit.energy,audit.traceIdentity] = audit_saved_traces(training,heldout,O);

writetable(audit.seeds,fullfile(outputDir,'Optimizer_Seed_Result_Integrity.csv'));
writetable(audit.ruleCells,fullfile(outputDir,'Optimizer_Active_Rule_Identity.csv'));
writetable(audit.history,fullfile(outputDir,'Optimizer_History_CSV_Integrity.csv'));
writetable(audit.wiring,fullfile(outputDir,'Optimizer_Controller_Wiring_Integrity.csv'));
if ~isempty(audit.probe)
    writetable(audit.probe,fullfile(outputDir,'Optimizer_Simulink_Slot_Probe.csv'));
end
writetable(audit.centroid,fullfile(outputDir,'Mamdani_Centroid_Limit.csv'));
writetable(audit.energy,fullfile(outputDir,'Optimizer_Regen_First_Mechanism.csv'));
writetable(audit.traceIdentity,fullfile(outputDir,'Optimizer_Saved_Trace_Identity.csv'));
save(fullfile(outputDir,'Optimizer_Result_Integrity.mat'),'audit','-v7');
fprintf(['Optimizer integrity: %d/%d seed checks, %d/%d convergence rows, %d/%d wiring checks. ', ...
    '%d saved cycle-strategy traces analyzed.\n'],nnz(audit.seeds.Pass),height(audit.seeds), ...
    nnz(audit.history.Pass),height(audit.history),nnz(audit.wiring.Pass),height(audit.wiring),height(audit.energy));
if ~isempty(audit.probe)
    fprintf('Simulink slot probe: %d/%d checks.\n',nnz(audit.probe.Pass),height(audit.probe));
end
end

function [seeds,rules,history] = check_runs(outputDir,O,P)
runsCSV = readtable(fullfile(outputDir,'Optimization_Independent_Runs.csv'),'TextType','string');
convergence = readtable(fullfile(outputDir,'Optimization_Convergence_Statistics.csv'));
methods = ["PSO","GWO"];
methodRuns = {O.psoRuns,O.gwoRuns};
raw = {O.rawPsoRules,O.rawGwoRules};
tuned = {O.psoRules,O.gwoRules};
active = O.cache.activeRules;
lo = 1;
hi = 5;
tol = 1e-11;
seedRows = {};
historyRows = {};
for a = 1:2
    method = methods(a);
    runs = methodRuns{a};
    cp = load(fullfile(outputDir,"Optimization_Checkpoint_v2_"+method+".mat"),'checkpoint');
    cp = cp.checkpoint;
    assert(numel(runs)>=20 && isequal([runs.seed],1:numel(runs)) && ...
        isequal([runs.seed],[cp.runs.seed]),'A completed sequential checkpoint is required for %s.',method);
    [~,winner] = min([runs.fitness]);
    assert(isequal(raw{a},runs(winner).rules),'Saved raw winner disagrees with earliest best %s seed.',method);
    restored = raw{a};
    restored(~active) = P.fuzzy.originalRules(~active);
    assert(isequal(tuned{a},restored),'Saved canonical %s rules disagree with raw winner and active-mask restoration.',method);
    other = methodRuns{3-a};
    for k = 1:numel(runs)
        r = runs(k);
        idx = runsCSV.Optimizer==method & runsCSV.Seed==r.seed;
        assert(nnz(idx)==1,'One per-seed CSV row is required for %s seed %d.',method,r.seed);
        first = r.history(1);
        last = r.history(end);
        fprintfTolerance = max(abs([first-runsCSV.InitialBestObjective(idx),last-runsCSV.BestObjective(idx)]));
        exactArchive = isequaln(r,cp.runs(k));
        sameInitial = abs(first-other(k).history(1))<tol;
        maximumPairedHistoryDifference = max(abs(r.history(:)-other(k).history(:)));
        entries = r.rules;
        validRules = isequal(size(entries),[5 5]) && all(entries>=lo & entries<=hi & entries==round(entries),'all');
        firstBestIteration = find(abs(r.history-last)<tol,1)-1;
        budget = r.expensiveSimulations+r.cachedEvaluations;
        budgetOK = cp.evaluationsPerRun==budget && runsCSV.ObjectiveEvaluations(idx)==budget && ...
            runsCSV.UniqueSimulationCalls(idx)==r.expensiveSimulations && ...
            runsCSV.ReusedObjectiveCalls(idx)==r.cachedEvaluations && numel(r.history)==cp.iterations+1;
        monotone = all(diff(r.history)<=tol);
        activeMatch = isequal(entries(active),tuned{a}(active));
        passed = exactArchive && fprintfTolerance<tol && abs(last-r.fitness)<tol && validRules && ...
            budgetOK && monotone && sameInitial;
        seedRows(end+1,:) = {method,r.seed,first,last,first-last,firstBestIteration, ...
            maximumPairedHistoryDifference,sameInitial,activeMatch,nnz(entries~=tuned{a}), ...
            budget,exactArchive,monotone,fprintfTolerance,passed}; %#ok<AGROW>
    end
    allHistories = cat(2,runs.history);
    for iteration = 0:size(allHistories,1)-1
        idx = convergence.Iteration==iteration;
        assert(nnz(idx)==1,'One aggregate row is required for iteration %d.',iteration);
        v = allHistories(iteration+1,:);
        stat = [mean(v),std(v,0),min(v),max(v)];
        stored = table2array(convergence(idx,cellstr(method+["_Mean","_Std","_Best","_Worst"])));
        err = max(abs(stat-stored));
        historyRows(end+1,:) = {method,iteration,stat(1),stat(2),stat(3),stat(4),err,err<tol}; %#ok<AGROW>
    end
end
seeds = cell2table(seedRows,'VariableNames',{'Optimizer','Seed','InitialBest','FinalBest','Improvement', ...
    'FirstFinalBestIteration','MaxPairedHistoryDifference','SameInitialBestAsOtherMethod', ...
    'ActiveRulesMatchCanonical','RawCellsDifferentFromCanonical','EvaluationCalls','CheckpointExactMatch', ...
    'MonotoneBestSoFar','MaxSeedCSVError','Pass'});
history = cell2table(historyRows,'VariableNames',{'Optimizer','Iteration','RecomputedMean', ...
    'RecomputedStd','RecomputedBest','RecomputedWorst','MaxAggregateCSVError','Pass'});
[i,j] = ndgrid(1:5);
rules = table(i(:),j(:),active(:),P.fuzzy.originalRules(:), ...
    O.rawPsoRules(:),O.rawGwoRules(:),O.psoRules(:),O.gwoRules(:), ...
    'VariableNames',{'IntensityRule','SOCRule','ReachableInUDDS','Baseline', ...
    'RawPSOWinner','RawGWOWinner','CanonicalPSO','CanonicalGWO'});
end

function [T,probe] = check_wiring(root,outputDir,O,training,runWiringProbe)
modelPath = fullfile(root,'06_Simulink','EV_Regenerative_Braking.slx');
model = 'EV_Regenerative_Braking';
opened = ~bdIsLoaded(model);
if opened, load_system(modelPath); end
modelCleanup = onCleanup(@() close_owned_model(model,opened)); %#ok<NASGU>
assert(strcmpi(get_param(model,'FileName'),modelPath), ...
    'Loaded model has the same name but is stored outside the audited project.');
w = get_param(model,'ModelWorkspace');
defaults = getVariable(w,'evModelDefaults');
names = ["PSO","GWO"];
rules = {O.psoRules,O.gwoRules};
stored = {defaults.simPsoRules,defaults.simGwoRules};
rows = {};
for i = 1:2
    method = names(i);
    canonical = rules{i};
    used = training.results(4+i).Trace.controller.rules;
    exported = readmatrix(fullfile(outputDir,"Fuzzy_"+method+"_Rules.csv"));
    [exportedFIS,syntaxOK,nativeOK,nativeStatus] = read_fis_export( ...
        fullfile(outputDir,"Fuzzy_"+method+".fis"),training.P);
    checks = {used,exported,exportedFIS,stored{i}};
    labels = ["Saved MATLAB trace","CSV export","Mamdani FIS export","Stored Simulink model defaults"];
    for j = 1:numel(checks)
        correct = isequal(canonical,checks{j});
        status = "Not applicable";
        if j==3
            correct = correct && syntaxOK && nativeOK;
            status = nativeStatus;
        end
        rows(end+1,:) = {method,4+i,labels(j),nnz(canonical~=checks{j}), ...
            status,correct}; %#ok<AGROW>
    end
end
[baselineExport,syntaxOK,nativeOK,nativeStatus] = read_fis_export( ...
    fullfile(outputDir,'Fuzzy_Baseline.fis'),training.P);
baseline = training.P.fuzzy.originalRules;
rows(end+1,:) = {"Baseline",4,"Mamdani FIS export",nnz(baseline~=baselineExport),nativeStatus, ...
    isequal(baseline,baselineExport) && syntaxOK && nativeOK};
T = cell2table(rows,'VariableNames',{'Optimizer','StrategyID','Source','RuleCellsDifferent','ReadfisStatus','Pass'});
probe = table();
if runWiringProbe, probe = probe_optimizer_slots(model,defaults,training.P); end
end

function [M,syntaxOK,nativeOK,nativeStatus] = read_fis_export(file,P)
text = fileread(file);
tokens = regexp(text,'(?m)^([1-5]) +([1-5]), +([1-5]) +\(1\) *: *1\s*$','tokens');
assert(numel(tokens)==25,'Expected 25 single-consequent Mamdani rules in %s.',file);
M = NaN(5);
for q = 1:numel(tokens)
    numbers = str2double(tokens{q});
    M(numbers(1),numbers(2)) = numbers(3);
end
assert(all(isfinite(M),'all'),'FIS export lacks one or more rule entries.');
tokenized = regexp(text,'(?m)^MF([1-5])=''([^'']+)'':''(trimf|trapmf)'',\[([^\]\r\n]+)\]\s*$','tokens');
expected = [P.fuzzy.zMF(:);P.fuzzy.socMF(:);P.fuzzy.kMF(:)];
labels = ["VL","L","M","H","VH"];
syntaxOK = numel(tokenized)==numel(expected);
if syntaxOK
    for i = 1:numel(expected)
        t = tokenized{i};
        j = mod(i-1,5)+1;
        syntaxOK = syntaxOK && str2double(t{1})==j && string(t{2})==labels(j) && ...
            strcmp(t{3},expected{i}.type) && isequal(sscanf(t{4},'%f').',expected{i}.p);
    end
end
nativeOK = true;
nativeStatus = "Unavailable. MATLAB syntax and values checked.";
if exist('readfis','file')~=0 && license('test','Fuzzy_Toolbox')
    try
        fis = readfis(file);
        nativeOK = numel(fis.Inputs)==2 && numel(fis.Outputs)==1 && numel(fis.Rules)==25;
        if nativeOK
            nativeStatus = "PASS";
        else
            nativeStatus = "FAIL. Unexpected inputs, outputs, or rule count.";
        end
    catch err
        nativeOK = false;
        nativeStatus = "FAIL. " + string(err.identifier);
    end
end
end

function close_owned_model(model,opened)
if opened && bdIsLoaded(model), close_system(model,0); end
end

function T = probe_optimizer_slots(model,defaults,P)
cycle = struct('time_s',[0;10;14;20;25],'speed_kmh',[0;52;52;0;0]);
P.sim.dt = defaults.simStep_s;
keys = {'strategyCode','simPsoRules','simGwoRules','cycleInput','simStep_s'};
exists = cellfun(@(n) evalin('base',sprintf('exist(''%s'',''var'')',n))~=0,keys);
original = cell(size(keys));
for j = find(exists), original{j} = evalin('base',keys{j}); end
rollback = onCleanup(@() restore_base_workspace(keys,exists,original)); %#ok<NASGU>
sentinel = {ones(5),5*ones(5)};
assignin('base','simPsoRules',sentinel{1});
assignin('base','simGwoRules',sentinel{2});
assignin('base','simStep_s',P.sim.dt);
assignin('base','cycleInput',[cycle.time_s cycle.speed_kmh/3.6]);
output = cell(2,1);
expectedError = zeros(2,1);
for i = 1:2
    assignin('base','strategyCode',4+i);
    native = sim(model,'StopTime','25','ReturnWorkspaceOutputs','on');
    signal = native.get('sim_RegenerativeForce_N');
    assert(isa(signal,'timeseries'),'Unexpected Simulink probe log format.');
    c = Build_Fuzzy_Controller(sprintf('Probe slot %d',4+i),P,sentinel{i});
    reference = EV_Simulate(cycle,P,c);
    assert(numel(signal.Time)==numel(reference.time_s) && ...
        max(abs(signal.Time(:)-reference.time_s(:)))<1e-7,'Slot probe sample times differ.');
    output{i} = signal.Data(1:end-1);
    expectedError(i) = max(abs(output{i}(:)-reference.regenForce_N(1:end-1)));
end
observedDifference = max(abs(output{1}(:)-output{2}(:)));
T = table((5:6)',[1;5],expectedError,repmat(observedDifference,2,1), ...
    expectedError<1e-6 & observedDifference>1,'VariableNames',{'StrategyID', ...
    'SentinelConsequent','MaxDifferenceFromOwnMATLABTrace_N','MaxDifferenceBetweenSlots_N','Pass'});
end

function restore_base_workspace(keys,exists,original)
for j = 1:numel(keys)
    if exists(j)
        assignin('base',keys{j},original{j});
    else
        evalin('base',['clear ' keys{j}]);
    end
end
end

function T = check_centroid(P,O)
% Centroid of the clipped right shoulder equals the centroid of a
% rectangle with the missing left triangular area and moment subtracted.
parameters = P.fuzzy.kMF{end}.p;
a = parameters(1);
b = parameters(2);
d = parameters(4);
assert(strcmp(P.fuzzy.kMF{end}.type,'trapmf') && parameters(3)==d && ...
    max(cellfun(@(mf) mf.p(end),P.fuzzy.kMF(1:end-1)))<=(a+d)/2, ...
    'Other consequent supports must lie below the shoulder limiting centroid.');
removedArea = (b-a)/2;
remainingArea = (d-a)-removedArea;
continuousLimit = ((d^2-a^2)/2-removedArea*(a+(b-a)/3))/remainingArea;
x = linspace(0,1,201);
mu = min(max((x-a)/(b-a),0),1);
sampledLimit = trapz(x,x.*mu)/trapz(x,mu);
PSO = Prepare_Fuzzy_Controller(Build_Fuzzy_Controller('PSO',P,O.psoRules),P);
GWO = Prepare_Fuzzy_Controller(Build_Fuzzy_Controller('GWO',P,O.gwoRules),P);
T = table(a,b,d,continuousLimit,sampledLimit,max(PSO.lookupK,[],'all'),max(GWO.lookupK,[],'all'),1, ...
    max(PSO.lookupK,[],'all')<=sampledLimit+1e-10 && ...
    max(GWO.lookupK,[],'all')<=sampledLimit+1e-10 && sampledLimit<1, ...
    'VariableNames',{'ShoulderStart','ShoulderPlateauStart','ShoulderEnd','ContinuousGlobalUpperBound', ...
    'Sampled201PointUpperBound','PSOFullGridMaximum','GWOFullGridMaximum','RegenFirstCoefficient','Pass'});
end

function [T,identity] = audit_saved_traces(training,heldout,O)
suite = heldout.suite;
cycleNames = ["UDDS","WLTC Class 3b","HWFET"];
traces = {arrayfun(@(r) r.Trace,training.results,'UniformOutput',false),{},{}};
field = matlab.lang.makeValidName('WLTC Class 3b');
if isfield(suite.traces,field), traces{2} = suite.traces.(field); end
if isfield(suite.traces,'HWFET'), traces{3} = suite.traces.HWFET; end
assert(~isempty(traces{2}),'Saved WLTC Class 3b traces are required.');
names = ["Conventional regen-first","Mamdani fuzzy baseline","PSO optimized fuzzy","GWO optimized fuzzy"];
rows = cell(0,1);
identityRows = {};
for i = 1:numel(cycleNames)
    if isempty(traces{i}), continue; end
    P = heldout.P;
    if i==1, P = training.P; end
    for j = 1:numel(names)
        tr = traces{i}{2+j};
        original = traces{i}{3};
        assert(isequal(tr.time_s,original.time_s),'Cycle-strategy sample times differ.');
        rows{end+1,1} = describe_braking(cycleNames(i),names(j),tr,original,P); %#ok<AGROW>
    end
    p = traces{i}{5};
    g = traces{i}{6};
    psoRulesMatch = isequal(p.controller.rules,O.psoRules);
    gwoRulesMatch = isequal(g.controller.rules,O.gwoRules);
    dspeed = max(abs(p.speed_mps-g.speed_mps));
    dsoc = max(abs(p.SOC-g.SOC));
    dforce = max(abs(p.regenForce_N-g.regenForce_N));
    dtorque = max(abs(p.motorTorque_Nm-g.motorTorque_Nm));
    denergy = abs(p.metrics.RecoveredEnergy_kWh-g.metrics.RecoveredEnergy_kWh);
    identityRows(end+1,:) = {cycleNames(i),psoRulesMatch,gwoRulesMatch,dspeed,dsoc,dforce,dtorque,denergy, ...
        psoRulesMatch && gwoRulesMatch && all([dspeed,dsoc,dforce,dtorque,denergy]<1e-10)}; %#ok<AGROW>
end
T = struct2table(vertcat(rows{:}));
identity = cell2table(identityRows,'VariableNames',{'Cycle','PSOTraceRuleMatch','GWOTraceRuleMatch', ...
    'MaxSpeedDifference_mps','MaxSOCDifference','MaxRegenerativeForceDifference_N', ...
    'MaxMotorTorqueDifference_Nm','RecoveredEnergyDifference_kWh','Pass'});
end

function row = describe_braking(cycle,strategy,tr,regenFirst,P)
q = (1:numel(tr.time_s)-1)';
v = tr.speed_mps(q);
soc = tr.SOC(q);
z = tr.brakeIntensity(q);
rpm = tr.motorSpeed_rpm(q);
omega = rpm*(2*pi/60);
regenForce = tr.regenForce_N(q);
frontFriction = tr.frontMechanicalForce_N(q);
frontAvailable = regenForce+frontFriction;
brake = tr.brakeDemand_N(q)>1;
weights = diff(tr.time_s);
speedFactor = min(max((v*3.6-P.motor.vCutKmh)/(P.motor.vFullKmh-P.motor.vCutKmh),0),1);
socFactor = min(max((P.battery.SOCmax-soc)/(P.battery.SOCmax-P.battery.SOCtaper),0),1);
limitEnabled = brake & z<=0.7 & speedFactor>0 & socFactor>0 & rpm<=P.motor.nMax & omega>1e-6;
k = zeros(size(q));
c = tr.controller;
if strcmpi(c.type,'fixed')
    k(limitEnabled) = c.k;
else
    enabled = find(limitEnabled);
    for i = 1:numel(enabled)
        m = enabled(i);
        k(m) = Evaluate_Fuzzy_Lookup(c,z(m),soc(m));
    end
end
rawTargetTorque = frontAvailable.*k*(P.vehicle.rw*P.vehicle.etaGear/P.vehicle.ig);
torqueLimit = zeros(size(q));
recoverySpeed = omega(limitEnabled);
powerLimit = P.motor.PregenMax./recoverySpeed;
chargeLimit = min(P.battery.PchargeMax,P.battery.IchargeMax*P.battery.V);
torque = min(P.motor.TregenMax,powerLimit);
for j = 1:5*(~isempty(torque))
    if P.motor.useEfficiencyMap
        eta = Motor_Efficiency(rpm(limitEnabled),-torque,P);
    else
        eta = P.motor.eta*ones(size(torque));
    end
    electricalLimit = (chargeLimit+P.battery.Paux)./(eta*P.motor.etaInverter.*recoverySpeed);
    torque = min(min(P.motor.TregenMax,powerLimit),electricalLimit);
end
torqueLimit(limitEnabled) = torque.*speedFactor(limitEnabled).*socFactor(limitEnabled);
targetCapBinds = limitEnabled & rawTargetTorque>torqueLimit+1e-8;
hardwareCapBinds = targetCapBinds & speedFactor>=1-1e-9 & socFactor>=1-1e-9;
lowSpeedTaperBinds = targetCapBinds & speedFactor<1-1e-9;
socTaperBinds = targetCapBinds & socFactor<1-1e-9;
appliedTorque = tr.motorTorque_Nm(q);
firstRecovered = regenFirst.regenPower_W(q);
recoveryDifference = firstRecovered-tr.regenPower_W(q);
regenTorqueDifference = regenFirst.motorTorque_Nm(q)-appliedTorque;
regenFirstBrake = regenFirst.brakeDemand_N(q)>1;
brakeIntervals = sum(weights(brake));
eligibleTime = sum(weights(limitEnabled));
[J,terms] = Fitness_Function(tr,P);
firstJ = Fitness_Function(regenFirst,P);
Ftol = 1e-6;
row = struct('Cycle',cycle,'Strategy',strategy,'BrakeDemandTime_s',brakeIntervals, ...
    'RegenEligibleTime_s',eligibleTime,'RegenCutoutTime_s',sum(weights(brake & ~limitEnabled)), ...
    'TargetCapBindsTime_s',sum(weights(targetCapBinds)), ...
    'UntaperedHardwareCapBindsTime_s',sum(weights(hardwareCapBinds)), ...
    'LowSpeedTaperBindsTime_s',sum(weights(lowSpeedTaperBinds)), ...
    'SOCTaperBindsTime_s',sum(weights(socTaperBinds)), ...
    'MinEligibleK',min_or_nan(k(limitEnabled)), ...
    'TimeWeightedMeanEligibleK',sum(k.*weights)/max(eligibleTime,eps), ...
    'MaxEligibleK',max([0;k(limitEnabled)]), ...
    'MeanBrakeMotorTorque_Nm',sum(appliedTorque(brake).*weights(brake))/max(brakeIntervals,eps), ...
    'PeakBrakeMotorTorque_Nm',max([0;appliedTorque(brake)]), ...
    'PeakFrontFrictionTorque_Nm',max([0;tr.frontFrictionTorque_Nm(q(brake))]), ...
    'RegenWheelEnergy_kWh',trapz(tr.time_s,tr.regenForce_N.*tr.speed_mps)/3.6e6, ...
    'FrictionWheelEnergy_kWh',tr.metrics.MechanicalBrakeEnergy_kWh, ...
    'ElectricRecoveredEnergy_kWh',tr.metrics.RecoveredEnergy_kWh, ...
    'StoredEnergy_kWh',tr.metrics.StoredEnergy_kWh,'NetBatteryEnergy_kWh',tr.metrics.NetBatteryEnergy_kWh, ...
    'RecoveryGapToRegenFirst_kWh',regenFirst.metrics.RecoveredEnergy_kWh-tr.metrics.RecoveredEnergy_kWh, ...
    'PositiveGapOnUncappedFuzzyTarget_kWh', ...
    sum(max(recoveryDifference(limitEnabled & ~targetCapBinds),0).*weights(limitEnabled & ~targetCapBinds))/3.6e6, ...
    'MaxBrakeMotorTorqueBelowRegenFirst_Nm',max([0;regenTorqueDifference(brake & regenFirstBrake)]), ...
    'MaxSpeedDifferenceFromRegenFirst_mps',max(abs(tr.speed_mps-regenFirst.speed_mps)), ...
    'MaxBrakeForceDifferenceFromRegenFirst_N',max(abs(tr.brakeActual_N-regenFirst.brakeActual_N)), ...
    'Objective',J,'ObjectiveGapToRegenFirst',J-firstJ, ...
    'RecoveryTerm',terms.RecoveredEnergyTerm,'TrackingTerm',terms.TrackingTerm,'JerkTerm',terms.JerkTerm, ...
    'LossTerm',terms.PowertrainLossTerm,'UnmetDemandPenalty',terms.InfeasibilityPenaltyTerm, ...
    'ConstraintPenalty',terms.ConstraintPenaltyTerm,'ConstraintFlagSamples',tr.metrics.ConstraintViolations, ...
    'UnmetDemandSamples',tr.metrics.InfeasibleSamples, ...
    'ForceAndSpeedSameAsRegenFirst',max(abs(tr.brakeActual_N-regenFirst.brakeActual_N))<Ftol && ...
    max(abs(tr.speed_mps-regenFirst.speed_mps))<Ftol);
end

function v = min_or_nan(x)
v = NaN;
if ~isempty(x), v = min(x); end
end
