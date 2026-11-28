function audit = Run_Optimization_Diagnostics(outputDir,legacyArchive,phase)
%RUN_OPTIMIZATION_DIAGNOSTICS Exercise objectives, fuzzy rules, and search updates.
% phase='initial' audits the original 1 s UDDS screen and both search algorithms.
% phase='final' compares stored research rules and conventional controls at 0.1 s.
% phase='both' runs both stages. Recorded MATLAB legacy evidence takes
% precedence over a reconstruction on the current model.
root = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(root));
if nargin < 1 || isempty(outputDir)
    outputDir = fullfile(root,'08_Results','generated');
end
if nargin < 2 || isempty(legacyArchive)
    legacyArchive = fullfile(root,'08_Results','legacy_optimizer');
end
if nargin < 3 || isempty(phase), phase = 'both'; end
phase = validatestring(phase,{'initial','final','both'});
if ~isfolder(outputDir), mkdir(outputDir); end
cycle = Load_Drive_Cycle(fullfile(root,'02_Driving_Cycles','UDDS.csv'));
P = EV_Parameters();
audit = struct();

if any(strcmp(phase,{'initial','both'}))
    P.sim.dt = 1;
    lookupStep = 0.01;
    legacyObjectivePath = fullfile(legacyArchive,'Legacy_Objective_Diagnostics.csv');
    legacyFlagsPath = fullfile(legacyArchive,'Legacy_ECE_Flag_Audit.csv');
    if isfile(legacyObjectivePath) && isfile(legacyFlagsPath)
        audit.legacyObjective = readtable(legacyObjectivePath,'TextType','string');
        audit.legacyConstraintFlags = readtable(legacyFlagsPath,'TextType','string');
        audit.legacyEvidenceSource = 'MATLAB source run before ECE and objective corrections';
    else
        controllers = standard_controllers(P);
        controllers = [controllers,{ ...
            Build_Fuzzy_Controller('Published Li GWO rules',P,P.fuzzy.publishedGwoRules), ...
            Build_Fuzzy_Controller('All consequents 1',P,ones(5)), ...
            Build_Fuzzy_Controller('All consequents 5',P,5*ones(5))}];
        candidateRows = cell(numel(controllers),1);
        for k = 1:numel(controllers)
            [candidateRows{k},~,flags] = evaluate(controllers{k},cycle,P,lookupStep);
        end
        audit.legacyObjective = struct2table(vertcat(candidateRows{:}));
        audit.legacyConstraintFlags = flags;
        audit.legacyEvidenceSource = 'Legacy score reconstructed using the current model';
        writetable(audit.legacyObjective,fullfile(outputDir,'Optimization_Reconstructed_Legacy_Objective.csv'));
        writetable(flags,fullfile(outputDir,'Optimization_Reconstructed_Legacy_Constraint_Flags.csv'));
    end
    allHigh = Build_Fuzzy_Controller('All consequents 5',P,5*ones(5));
    allHigh = Prepare_Fuzzy_Controller(allHigh,P,lookupStep,lookupStep);
    allHighTrace = EV_Simulate(cycle,P,allHigh);
    [archivedRuns,archivedRules,archivedHistory] = audit_archive(legacyArchive,P,audit.legacyObjective);
    [audit.ruleActivity,audit.perturbations] = audit_rule_cells(cycle,P,lookupStep,allHighTrace);
    [audit.searchChecks,audit.trajectory,audit.toyConvergence] = audit_search_updates();
    audit.archivedRuns = archivedRuns;
    audit.archivedRules = archivedRules;
    audit.archivedHistory = archivedHistory;
    writetable(audit.ruleActivity,fullfile(outputDir,'Optimization_UDDS_Rule_Activity.csv'));
    writetable(audit.perturbations,fullfile(outputDir,'Optimization_Rule_Perturbations.csv'));
    writetable(audit.searchChecks,fullfile(outputDir,'Optimization_Algorithm_Checks.csv'));
    writetable(audit.trajectory,fullfile(outputDir,'Optimization_Algorithm_Toy_Candidates.csv'));
    writetable(audit.toyConvergence,fullfile(outputDir,'Optimization_Algorithm_Toy_Convergence.csv'));
    if ~isempty(archivedRuns)
        writetable(archivedRuns,fullfile(outputDir,'Optimization_Legacy_Checkpoint_Audit.csv'));
        writetable(archivedRules,fullfile(outputDir,'Optimization_Legacy_Checkpoint_Rules.csv'));
        writetable(archivedHistory,fullfile(outputDir,'Optimization_Legacy_Checkpoint_Convergence.csv'));
    end
    save(fullfile(outputDir,'Optimization_Initial_Diagnostics.mat'),'audit','-v7');
    fprintf('Initial optimizer audit: %d objective cases, %d rule perturbations, %d algorithm checks.\n', ...
        height(audit.legacyObjective),height(audit.perturbations),height(audit.searchChecks));
end

if any(strcmp(phase,{'final','both'}))
    optFile = fullfile(outputDir,'Optimization_Results.mat');
    if ~isfile(optFile)
        error('OptimizationDiagnostics:MissingResults','Final optimizer MAT file is missing: %s',optFile);
    end
    data = load(optFile,'Optimization_Results');
    O = data.Optimization_Results;
    if ~all(isfield(O,{'psoRuns','gwoRuns','psoRules','gwoRules'})) || ...
            numel(O.psoRuns) < 20 || numel(O.gwoRuns) < 20
        error('OptimizationDiagnostics:IncompleteResults','At least 20 completed runs per method are required.');
    end
    P.sim.dt = 0.1;
    lookupStep = 0.0025;
    controllers = [standard_controllers(P),{ ...
        Build_Fuzzy_Controller('PSO optimized fuzzy',P,O.psoRules), ...
        Build_Fuzzy_Controller('GWO optimized fuzzy',P,O.gwoRules)}];
    candidateRows = cell(numel(controllers),1);
    for k = 1:numel(controllers)
        candidateRows{k} = evaluate(controllers{k},cycle,P,lookupStep);
    end
    audit.finalObjective = struct2table(vertcat(candidateRows{:}));
    audit.finalRules = compare_rules(P.fuzzy.originalRules,O.psoRules,O.gwoRules);
    writetable(audit.finalObjective,fullfile(outputDir,'Optimization_Final_Objective_Breakdown.csv'));
    writetable(audit.finalRules,fullfile(outputDir,'Optimization_Final_Rule_Comparison.csv'));
    save(fullfile(outputDir,'Optimization_Final_Diagnostics.mat'),'audit','-v7');
    fprintf('Final optimizer audit: %d controllers compared at 0.1 s.\n',height(audit.finalObjective));
end
end

function controllers = standard_controllers(P)
controllers = { ...
    struct('name','Mechanical only','type','fixed','k',0), ...
    struct('name','Conventional fixed k=0.5','type','fixed','k',0.5), ...
    struct('name','Conventional regen-first','type','fixed','k',1), ...
    Build_Fuzzy_Controller('Mamdani fuzzy baseline',P,P.fuzzy.originalRules)};
end

function [row,tr,flags] = evaluate(controller,cycle,P,lookupStep)
controller = Prepare_Fuzzy_Controller(controller,P,lookupStep,lookupStep);
tr = EV_Simulate(cycle,P,controller);
[J,terms] = Fitness_Function(tr,P);
m = tr.metrics;
q = (1:numel(tr.time_s)-1).';
times = tr.time_s(q);
z = tr.brakeIntensity(q);
G = P.vehicle.m*P.vehicle.g;
demand = tr.brakeDemand_N(q);
available = tr.regenForce_N(q)+tr.frontMechanicalForce_N(q);
evaluateECE = z > 0.2 & z < 0.8 & demand > 0;
rawECE = zeros(size(z));
rawECE(evaluateECE) = G*(z(evaluateECE)+0.07).* ...
    (P.vehicle.b+z(evaluateECE)*P.vehicle.h)/(0.85*P.vehicle.L);
scaledECE = min(rawECE./max(G*z,eps),1).*demand;
legacyFlags = evaluateECE & (available+1 < min(demand,rawECE));
scaledFlags = evaluateECE & (available+1 < scaledECE);
legacyConstraintCount = nnz(legacyFlags | tr.motorViolation(q) | ...
    tr.currentViolation(q) | tr.socViolation(q));
legacyDemandPenalty = 20*m.InfeasibleSamples/numel(tr.time_s);
legacyConstraintPenalty = 1000*legacyConstraintCount;
physicalTerms = terms.RecoveredEnergyTerm+terms.TrackingTerm+terms.JerkTerm+terms.PowertrainLossTerm;
legacyJ = physicalTerms+legacyDemandPenalty+legacyConstraintPenalty;
peakUnmet = max([0;demand-tr.brakeActual_N(q)]);
shaftTorque = abs(tr.motorTorque_Nm(q));
shaftPower = shaftTorque.*tr.motorSpeed_rpm(q)*2*pi/60;
traction = tr.tractionForce_N(q)>0;
braking = z>0;
chargingPower = max(tr.regenPower_W(q)-P.battery.Paux,0);
chargeLimit = min(P.battery.PchargeMax,P.battery.IchargeMax*P.battery.V);
overChargePower = chargingPower>chargeLimit+1e-5;
overDischargeCurrent = tr.batteryCurrent_A(q)<-P.battery.IdischargeMax-1e-8;
overSpeed = shaftTorque>1e-8 & tr.motorSpeed_rpm(q)>P.motor.nMax+1e-8;
overTorque = (traction & shaftTorque>P.motor.Tmax+1e-8) | ...
    (braking & shaftTorque>P.motor.TregenMax+1e-8);
overPower = (traction & shaftPower>P.motor.Pmax+1e-6) | ...
    (braking & shaftPower>P.motor.PregenMax+1e-6);
outsideSOC = any(tr.SOC<P.battery.SOCmin-1e-9 | tr.SOC>P.battery.SOCmax+1e-9);
reported = legacyFlags | scaledFlags | tr.eceViolation(q);
flags = table(times(reported),z(reported),demand(reported),available(reported), ...
    rawECE(reported),min(demand(reported),rawECE(reported)),scaledECE(reported), ...
    legacyFlags(reported),scaledFlags(reported),tr.eceViolation(reported), ...
    'VariableNames',{'Time_s','BrakeIntensity','Demand_N','AvailableFront_N', ...
    'RawECE_N','LegacyThreshold_N','ScaledThreshold_N','LegacyFlag','ScaledFlag','CurrentModelFlag'});
row = struct('Controller',string(controller.name),'TimeStep_s',P.sim.dt, ...
    'LookupStep_zSOC',lookupStep,'RecoveredEnergy_kWh',m.RecoveredEnergy_kWh, ...
    'StoredEnergy_kWh',m.StoredEnergy_kWh,'NetBatteryEnergy_kWh',m.NetBatteryEnergy_kWh, ...
    'SpeedRMSE_kmh',m.SpeedRMSE_kmh,'JerkRMS_mPerS3',m.JerkRMS_mPerS3, ...
    'PowertrainLoss_kWh',m.PowertrainLoss_kWh, ...
    'RecoveredEnergyTerm',terms.RecoveredEnergyTerm,'TrackingTerm',terms.TrackingTerm, ...
    'JerkTerm',terms.JerkTerm,'PowertrainLossTerm',terms.PowertrainLossTerm, ...
    'InfeasibilityPenaltyTerm',terms.InfeasibilityPenaltyTerm, ...
    'ConstraintPenaltyTerm',terms.ConstraintPenaltyTerm,'CorrectedObjective',J, ...
    'LegacyInfeasibilityPenaltyTerm',legacyDemandPenalty, ...
    'LegacyConstraintPenaltyTerm',legacyConstraintPenalty,'LegacyObjective',legacyJ, ...
    'LegacyECEFlags',nnz(legacyFlags),'ScaledECEFlags',nnz(scaledFlags), ...
    'ModelECEFlags',m.ECEViolations,'MotorViolationSamples',m.MotorViolations, ...
    'CurrentViolationSamples',m.CurrentViolations,'SOCViolationSamples',m.SOCViolations, ...
    'InfeasibleDemandSamples',m.InfeasibleSamples,'MaximumUnmetBrakeForce_N',peakUnmet, ...
    'TractionShaftPowerViolations',nnz(traction & shaftPower>P.motor.Pmax+1e-6), ...
    'RegenShaftPowerViolations',nnz(braking & shaftPower>P.motor.PregenMax+1e-6), ...
    'TorqueLimitViolations',nnz(overTorque),'MotorSpeedViolations',nnz(overSpeed), ...
    'PreClipChargePowerViolations',nnz(overChargePower), ...
    'DischargeCurrentViolations',nnz(overDischargeCurrent), ...
    'PeakTractionShaftPower_W',max([0;shaftPower(traction)]), ...
    'PeakRegenShaftPower_W',max([0;shaftPower(braking)]), ...
    'PeakChargeCurrent_A',m.PeakChargeCurrent_A,'MinSOC_pct',100*min(tr.SOC), ...
    'MaxSOC_pct',100*max(tr.SOC),'ConstraintFeasible', ...
    m.ConstraintViolations==0 && m.InfeasibleSamples==0 && ~any(scaledFlags) && ...
    ~any(overTorque | overSpeed | overPower | overChargePower | overDischargeCurrent) && ~outsideSOC);
end

function [activity,perturbations] = audit_rule_cells(cycle,P,lookupStep,reference)
% A cell has sampled support if it fires at an interpolation corner of a
% sample producing nonzero regeneration in the all-high reference trace.
samples = find(reference.regenForce_N(1:end-1)>0);
z = reference.brakeIntensity(samples);
soc = reference.SOC(samples);
zFloor = max(0,floor(z/lookupStep)*lookupStep);
zCeil = min(0.7,zFloor+lookupStep);
sFloor = 0.3+floor((soc-0.3)/lookupStep)*lookupStep;
sCeil = min(0.9,sFloor+lookupStep);
[row,col] = ndgrid(1:5);
supportCount = zeros(25,1);
lowDelta = zeros(25,1);
baselineDelta = zeros(25,1);
regenDelta = zeros(25,1);
speedMaxDelta = zeros(25,1);
frictionMaxDelta = zeros(25,1);
allHighJ = Fitness_Function(reference,P);
base = Build_Fuzzy_Controller('baseline',P);
base = Prepare_Fuzzy_Controller(base,P,lookupStep,lookupStep);
baseline = EV_Simulate(cycle,P,base);
baselineJ = Fitness_Function(baseline,P);
for k = 1:25
    i = row(k); j = col(k);
    az = max(membership(zFloor,P.fuzzy.zMF{i}),membership(zCeil,P.fuzzy.zMF{i}));
    as = max(membership(sFloor,P.fuzzy.socMF{j}),membership(sCeil,P.fuzzy.socMF{j}));
    supportCount(k) = nnz(az>1e-12 & as>1e-12);
    rules = 5*ones(5);
    rules(i,j) = 1;
    trial = Build_Fuzzy_Controller('all-high single cell changed to 1',P,rules);
    trial = Prepare_Fuzzy_Controller(trial,P,lookupStep,lookupStep);
    trial = EV_Simulate(cycle,P,trial);
    lowDelta(k) = Fitness_Function(trial,P)-allHighJ;
    regenDelta(k) = trial.metrics.RecoveredEnergy_kWh-reference.metrics.RecoveredEnergy_kWh;
    speedMaxDelta(k) = max(abs(trial.speed_mps-reference.speed_mps));
    frictionMaxDelta(k) = max(abs(trial.frontFrictionTorque_Nm-reference.frontFrictionTorque_Nm));
    rules = P.fuzzy.originalRules;
    rules(i,j) = 5;
    trial = Build_Fuzzy_Controller('baseline single cell changed to 5',P,rules);
    trial = Prepare_Fuzzy_Controller(trial,P,lookupStep,lookupStep);
    trial = EV_Simulate(cycle,P,trial);
    baselineDelta(k) = Fitness_Function(trial,P)-baselineJ;
end
activity = table(row(:),col(:),supportCount,supportCount>0, ...
    'VariableNames',{'IntensityRule','SOCRule','SamplesWithCornerSupport','ObservedSupport'});
perturbations = table(row(:),col(:),P.fuzzy.originalRules(:),lowDelta,baselineDelta, ...
    regenDelta,speedMaxDelta,frictionMaxDelta, ...
    'VariableNames',{'IntensityRule','SOCRule','BaselineConsequent', ...
    'ObjectiveDeltaAllHighCellTo1','ObjectiveDeltaBaselineCellTo5', ...
    'RecoveredEnergyDeltaAllHighCellTo1_kWh','MaxSpeedDeltaAllHighCellTo1_mps', ...
    'MaxFrontFrictionTorqueDeltaAllHighCellTo1_Nm'});
end

function mu = membership(x,mf)
p = mf.p;
if strcmp(mf.type,'trimf')
    mu = max(min((x-p(1))/(p(2)-p(1)+eps),(p(3)-x)/(p(3)-p(2)+eps)),0);
else
    mu = max(min(min((x-p(1))/(p(2)-p(1)+eps),1),(p(4)-x)/(p(4)-p(3)+eps)),0);
    mu(x>=p(2) & x<=p(3)) = 1;
end
end

function [summary,ruleTable,historyTable] = audit_archive(folder,P,legacyObjective)
summary = table();
ruleTable = table();
historyTable = table();
if isempty(folder) || ~isfolder(folder), return; end
for method = ["PSO","GWO"]
    path = fullfile(folder,"Optimization_Checkpoint_"+method+".mat");
    if ~isfile(path), continue; end
    data = load(path,'checkpoint');
    for k = 1:numel(data.checkpoint.runs)
        run = data.checkpoint.runs(k);
        replayMatch = legacyObjective.Controller == method+" seed "+run.seed;
        replay = NaN;
        if any(replayMatch), replay = legacyObjective.LegacyObjective(find(replayMatch,1)); end
        item = table(method,run.seed,run.history(1),run.fitness,replay,abs(run.fitness-replay), ...
            nnz(P.fuzzy.originalRules~=run.rules),'VariableNames', ...
            {'Optimizer','Seed','ArchivedInitialObjective','ArchivedBestObjective','OriginalSourceReplayObjective', ...
            'AbsoluteReplayDifference','RulesDifferentFromBaseline'});
        summary = [summary;item]; %#ok<AGROW>
        ids = (1:25)';
        [ri,ci] = ind2sub([5 5],ids);
        rules = table(repmat(method,25,1),repmat(run.seed,25,1),ri,ci, ...
            P.fuzzy.originalRules(:),run.rules(:),P.fuzzy.originalRules(:)~=run.rules(:), ...
            'VariableNames',{'Optimizer','Seed','IntensityRule','SOCRule','BaselineConsequent', ...
            'ArchivedConsequent','DifferentFromBaseline'});
        ruleTable = [ruleTable;rules]; %#ok<AGROW>
        n = numel(run.history);
        history = table(repmat(method,n,1),repmat(run.seed,n,1),(0:n-1)',run.history(:), ...
            'VariableNames',{'Optimizer','Seed','Iteration','BestObjective'});
        historyTable = [historyTable;history]; %#ok<AGROW>
    end
end
end

function T = compare_rules(baseline,pso,gwo)
ids = (1:25)';
[ri,ci] = ind2sub([5 5],ids);
T = table(ri,ci,baseline(:),pso(:),gwo(:),pso(:)-baseline(:),gwo(:)-baseline(:), ...
    'VariableNames',{'IntensityRule','SOCRule','BaselineConsequent','PSOConsequent','GWOConsequent', ...
    'PSOMinusBaseline','GWOMinusBaseline'});
end

function [checks,trajectory,convergence] = audit_search_updates()
% A bounded integer target permits a direct score and independent best-so-far
% reconstruction from every objective call. Repeated seed 11 checks RNG
% reproducibility. Seed 29 checks that another initial population is drawn.
savedState = rng;
restore = onCleanup(@() rng(savedState)); %#ok<NASGU>
seedInitial = ones(2);
target = [5 2;3 4];
opts = struct('seed',11,'population',8,'iterations',20,'lowerBound',1,'upperBound',5, ...
    'maxVelocity',2,'inertiaStart',0.9,'inertiaEnd',0.4,'cognitive',2,'social',2);
budget = opts.population*(opts.iterations+1);
candidates = zeros(budget,numel(target));
scores = zeros(budget,1);
index = 0;
checks = table();
trajectory = table();
convergence = table();
optimizers = {@PSO_Optimizer,@GWO_Optimizer};
labels = ["PSO","GWO"];
for a = 1:numel(optimizers)
    optimize = optimizers{a};
    method = labels(a);
    for repeat = 1:3
        opts.seed = 11;
        if repeat == 3, opts.seed = 29; end
        index = 0;
        [rules,history,best] = optimize(@record_candidate,seedInitial,opts);
        recorded = candidates(1:index,:);
        fit = scores(1:index);
        endpoints = (opts.population:opts.population:index).';
        independentBest = cummin(min(reshape(fit,opts.population,[]),[],1)).';
        monotonic = all(diff(history)<=0);
        matchesHistory = isequal(history(:),independentBest(:));
        correctBest = best==min(fit) && best==target_error(rules,target);
        bounded = all(recorded>=opts.lowerBound & recorded<=opts.upperBound & ...
            recorded==round(recorded),'all');
        changed = any(any(recorded(1+opts.population:end,:) ~= ...
            repmat(recorded(1:opts.population,:),opts.iterations,1)));
        initialIncluded = isequal(recorded(1,:),seedInitial(:).');
        firstUpdateMatches = verify_first_update(method,opts,seedInitial,target,recorded);
        repeatCheck = true;
        seedCheck = true;
        if repeat == 1
            reference = recorded;
            referenceScores = fit;
        elseif repeat == 2
            repeatCheck = isequal(recorded,reference) && isequal(fit,referenceScores);
        else
            seedCheck = ~isequal(recorded(2:opts.population,:),reference(2:opts.population,:));
        end
        improved = best < history(1);
        pass = index==budget && monotonic && matchesHistory && correctBest && bounded && changed && ...
            initialIncluded && firstUpdateMatches && repeatCheck && seedCheck;
        checks = [checks;table(method,opts.seed,repeat,budget,index,size(unique(recorded,'rows'),1), ...
            history(1),best,improved,monotonic,matchesHistory,correctBest,bounded,changed, ...
            initialIncluded,firstUpdateMatches,repeatCheck,seedCheck,pass,'VariableNames', ...
            {'Optimizer','Seed','Trial','ExpectedCalls','ObservedCalls','UniqueCandidates', ...
            'InitialBest','FinalBest','Improved','MonotonicHistory','HistoryMatchesLoggedEvaluations', ...
            'ReturnedSolutionMatchesMinimum','AllCandidatesIntegerAndBounded','PopulationChanged', ...
            'ContainsInitialRules','FirstUpdateMatchesEquations','RepeatedSeedMatches', ...
            'DifferentSeedPopulationChanges','Pass'})]; %#ok<AGROW>
        call = (1:index)';
        iteration = floor((call-1)/opts.population);
        member = mod(call-1,opts.population)+1;
        trajectory = [trajectory;table(repmat(method,index,1),repmat(opts.seed,index,1), ...
            repmat(repeat,index,1),call,iteration,member,recorded(:,1),recorded(:,2), ...
            recorded(:,3),recorded(:,4),fit,'VariableNames', ...
            {'Optimizer','Seed','Trial','Call','Iteration','Member','R1','R2','R3','R4','Objective'})]; %#ok<AGROW>
        n = numel(history);
        convergence = [convergence;table(repmat(method,n,1),repmat(opts.seed,n,1), ...
            repmat(repeat,n,1),(0:n-1)',endpoints,history(:),independentBest(:), ...
            'VariableNames',{'Optimizer','Seed','Trial','Iteration','CumulativeEvaluations', ...
            'ReportedBest','RecomputedBest'})]; %#ok<AGROW>
    end
end

    function J = record_candidate(rules)
        index = index+1;
        J = target_error(rules,target);
        candidates(index,:) = rules(:).';
        scores(index) = J;
    end
end

function match = verify_first_update(method,opts,knownInitial,target,logged)
% Independently reconstruct the first generation from RNG and closed-form
% equations. At PSO iteration 1 both the momentum and cognitive terms vanish
% because initial velocities are zero and positions equal personal bests.
savedState = rng;
restore = onCleanup(@() rng(savedState)); %#ok<NASGU>
rng(opts.seed,'twister');
n = opts.population;
d = numel(knownInitial);
positions = opts.lowerBound + (opts.upperBound-opts.lowerBound)*rand(n,d);
positions(1,:) = knownInitial(:).';
initialError = sum((round(positions)-target(:).').^2,2);
[~,rank] = sort(initialError,'ascend');
expected = zeros(n,d);
for i = 1:n
    leader = positions(rank(1),:);
    if method=="PSO"
        rand(1,d); % The first draw multiplies the zero cognitive difference.
        socialDraw = rand(1,d);
        step = opts.social*socialDraw.*(leader-positions(i,:));
        step = min(max(step,-opts.maxVelocity),opts.maxVelocity);
        expected(i,:) = positions(i,:)+step;
    else
        proposals = zeros(3,d);
        for j = 1:3
            leader = positions(rank(j),:);
            deltaFactor = 4*rand(1,d)-2;
            perception = 2*rand(1,d);
            proposals(j,:) = leader-deltaFactor.*abs(perception.*leader-positions(i,:));
        end
        expected(i,:) = mean(proposals,1);
    end
end
expected = round(min(max(expected,opts.lowerBound),opts.upperBound));
match = isequal(round(positions),logged(1:n,:)) && isequal(expected,logged(n+(1:n),:));
end

function J = target_error(rules,target)
J = sum((rules-target).^2,'all');
end
