function results = run_project(cycleFile, mode, exportResults)
%RUN_PROJECT Simulate controller comparison and optionally optimize fuzzy rules.
% results = run_project() uses a clearly illustrative stop-and-go cycle.
% results = run_project(cycleFile, 'research') uses an imported cycle and
% 25-member, 20-iteration, 20-seed PSO and GWO searches.

root = fileparts(mfilename('fullpath'));
addpath(genpath(root));
if nargin < 1
    cycleFile = [];
end
if nargin < 2 || isempty(mode)
    mode = 'quick';
end
if nargin < 3, exportResults = true; end
mode = lower(char(mode));
fprintf('Isaac Oguns | EV regenerative braking simulation\n');
P = EV_Parameters();
outDir = fullfile(root, '08_Results', 'generated');
if ~exist(outDir, 'dir'), mkdir(outDir); end

if isempty(cycleFile)
    if strcmp(mode, 'research')
        error('Research mode requires an imported cycle CSV; the demo is not a standardized cycle.');
    end
    cycle = Generate_Demo_Cycle();
    cycleName = 'Illustrative stop-and-go demo';
else
    cycle = Load_Drive_Cycle(cycleFile);
    cycleName = char(cycle.name);
    % Bundled one-hertz cycles use a practical 0.1 s vehicle step for the
    % quick/no-optimization dashboard modes; the demo keeps its default step.
    if ~strcmp(mode,'research'), P.sim.dt=0.1; end
end

baselineController = Build_Fuzzy_Controller('baseline',P);
ruleBase = baselineController.rules;
controllerSpecs = {
    struct('name','Mechanical only','type','fixed','k',0,'rules',ruleBase), ...
    struct('name','Conventional fixed k=0.5','type','fixed','k',0.5,'rules',ruleBase), ...
    struct('name','Conventional regen-first','type','fixed','k',1,'rules',ruleBase), ...
    struct('name','Mamdani fuzzy baseline','type','fuzzy','k',NaN,'rules',ruleBase)};
optimization = struct();

if strcmp(mode,'validated')
    trained=load(fullfile(outDir,'Optimization_Results.mat'),'Optimization_Results');
    O=trained.Optimization_Results;
    assert(isfield(O,'objectiveVersion') && strcmp(O.objectiveVersion,"ECE-scaled-v2") && ...
        numel(O.psoRuns)>=20 && numel(O.gwoRuns)>=20, ...
        'Run the corrected research suite to obtain validated optimization rules.');
    controllerSpecs{end+1}=Build_Fuzzy_Controller('PSO-optimized fuzzy',P,O.psoRules);
    controllerSpecs{end+1}=Build_Fuzzy_Controller('GWO-optimized fuzzy',P,O.gwoRules);
    exportResults=false;
elseif ~strcmp(mode, 'noopt')
    switch mode
        case 'quick'
            opt.population = 8;
            opt.iterations = 5;
            opt.independentRuns = 1;
            opt.firstSeed = 1;
        case 'research'
            opt.population = 25;
            opt.iterations = 20;
            opt.independentRuns = 20;
            opt.firstSeed = 1;
        otherwise
            error('Mode must be ''quick'', ''noopt'', or ''research''.');
    end
    opt.lowerBound = 1;
    opt.upperBound = 5;
    opt.maxVelocity = 2;
    opt.cognitive = 2;
    opt.social = 2;
    opt.inertiaStart = 0.9;
    opt.inertiaEnd = 0.4;

    Popt = P;
    if strcmp(mode,'research')
        Popt.sim.dt = 0.1;
        gridStep = 0.0025;
    else
        Popt.sim.dt = 1.0;
        gridStep = 0.01;
    end
    parallelInfo=ver('parallel');
    optimization.parallelToolboxAvailable=~isempty(parallelInfo) && ...
        exist('parpool','file')==2 && license('test','Distrib_Computing_Toolbox');
    optimization.localCoreCount=feature('numcores');
    [objective,cacheInfo] = Prepare_Optimization_Objective(cycle,Popt,gridStep);
    evaluator = cacheInfo();
    opt.signature = checkpoint_signature(root,cycle,Popt,gridStep,opt);
    opt.checkpoint = strcmp(mode,'research');
    if opt.checkpoint
        writetable(evaluator.checks,fullfile(outDir,'Cache_Equivalence_Validation.csv'));
        fprintf('Search is serial. %d/25 rule cells reachable at the screening bounds.\n',nnz(evaluator.activeRules));
    end
    psoTimer = tic;
    [psoRules, psoHistory, psoRuns, psoParallel] = run_repeated( ...
        @PSO_Optimizer, objective, ruleBase, opt, outDir, 'PSO',cacheInfo);
    psoTime = toc(psoTimer);
    gwoTimer = tic;
    [gwoRules, gwoHistory, gwoRuns, gwoParallel] = run_repeated( ...
        @GWO_Optimizer, objective, ruleBase, opt, outDir, 'GWO',cacheInfo);
    gwoTime = toc(gwoTimer);
    optimization.psoHistory = psoHistory;
    optimization.gwoHistory = gwoHistory;
    optimization.psoRuns = psoRuns;
    optimization.gwoRuns = gwoRuns;
    optimization.cache = cacheInfo();
    % Training provides no identification of unreachable consequents.
    % Preserve their published baseline values for subsequent validation.
    active = optimization.cache.activeRules;
    optimization.rawPsoRules = psoRules;
    optimization.rawGwoRules = gwoRules;
    psoRules(~active) = ruleBase(~active);
    gwoRules(~active) = ruleBase(~active);
    optimization.psoRules = psoRules;
    optimization.gwoRules = gwoRules;
    optimization.psoTime_s = psoTime;
    optimization.gwoTime_s = gwoTime;
    optimization.objectiveEvaluationsPerRun = opt.population*(opt.iterations+1);
    optimization.optimizationDt_s = Popt.sim.dt;
    optimization.optimizationLookupGridStep = gridStep;
    optimization.objectiveVersion = "ECE-scaled-v2";
    optimization.parallelUsed = psoParallel && gwoParallel;
    controllerSpecs{end+1} = struct('name','PSO-optimized fuzzy','type','fuzzy','k',NaN,'rules',psoRules);
    controllerSpecs{end+1} = struct('name','GWO-optimized fuzzy','type','fuzzy','k',NaN,'rules',gwoRules);
end

if strcmp(mode,'research')
    P.sim.dt = 0.1;
end

results = repmat(struct('Name','','Trace',struct(),'Metrics',struct()), 1, numel(controllerSpecs));
for i = 1:numel(controllerSpecs)
    spec = controllerSpecs{i};
    trace = EV_Simulate(cycle, P, spec);
    results(i).Name = spec.name;
    results(i).Trace = trace;
    results(i).Metrics = trace.metrics;
end

if exportResults
    Generate_Results(results, cycle, P, optimization, cycleName, outDir);
    if isfield(optimization,'psoRuns')
        write_optimization_statistics(optimization,outDir);
    end
    fprintf('Results written to: %s\n', outDir);
end
fprintf('Completed %d strategies on: %s\n', numel(results), cycleName);
end

function signature = checkpoint_signature(root,cycle,P,gridStep,opt)
% Reject incompatible checkpoints after any numerical input or code change.
relativeFiles = { ...
    '03_Mathematical_Models/EV_Step.m','03_Mathematical_Models/EV_Simulate.m', ...
    '03_Mathematical_Models/Brake_Distribution.m','01_Parameters/Motor_Efficiency.m', ...
    '01_Parameters/Motor_Efficiency_Map.csv','04_Controllers/Evaluate_Fuzzy_Lookup.m', ...
    '04_Controllers/Prepare_Fuzzy_Controller.m','05_Optimization/Fitness_Function.m', ...
    '05_Optimization/Prepare_Optimization_Objective.m', ...
    '05_Optimization/PSO_Optimizer.m','05_Optimization/GWO_Optimizer.m'};
sources = cellfun(@(f)fileread(fullfile(root,f)),relativeFiles,'UniformOutput',false);
signature = struct('version','ECE-scaled-v2','P',P,'cycleTime_s',cycle.time_s, ...
    'cycleSpeed_kmh',cycle.speed_kmh,'gridStep',gridStep,'options',opt,'sources',{sources});
end

function write_optimization_statistics(optimization,outDir)
runRows={};
algorithms={'PSO','GWO'};
fields={'psoRuns','gwoRuns'};
for a=1:2
    runs=optimization.(fields{a});
    for r=1:numel(runs)
        runRows(end+1,:)={algorithms{a},runs(r).seed,runs(r).fitness, ...
            runs(r).elapsed_s,optimization.objectiveEvaluationsPerRun, ...
            optimization.optimizationLookupGridStep,runs(r).history(1), ...
            runs(r).expensiveSimulations,runs(r).cachedEvaluations}; %#ok<AGROW>
    end
end
runTable=cell2table(runRows,'VariableNames',{'Optimizer','Seed','BestObjective', ...
    'Elapsed_s','ObjectiveEvaluations','FuzzyLookupStep_zSOC','InitialBestObjective', ...
    'UniqueSimulationCalls','ReusedObjectiveCalls'});
writetable(runTable,fullfile(outDir,'Optimization_Independent_Runs.csv'));
summaryRows={};
for a=1:2
    mask=strcmp(runTable.Optimizer,algorithms{a});
    vals=runTable.BestObjective(mask);
    times=runTable.Elapsed_s(mask);
    summaryRows(end+1,:)={algorithms{a},numel(vals),mean(vals),std(vals,0), ...
        min(vals),max(vals),mean(times),optimization.objectiveEvaluationsPerRun}; %#ok<AGROW>
end
summary=cell2table(summaryRows,'VariableNames',{'Optimizer','IndependentRuns', ...
    'MeanBestObjective','StdBestObjective','Best','Worst','MeanElapsed_s', ...
    'ObjectiveEvaluationsPerRun'});
writetable(summary,fullfile(outDir,'Optimization_Statistics.csv'));
histRows={};
for it=1:numel(optimization.psoRuns(1).history)
    p=arrayfun(@(r)r.history(it),optimization.psoRuns);
    g=arrayfun(@(r)r.history(it),optimization.gwoRuns);
    histRows(end+1,:)={it-1,mean(p),std(p,0),min(p),max(p), ...
        mean(g),std(g,0),min(g),max(g)}; %#ok<AGROW>
end
history=cell2table(histRows,'VariableNames',{'Iteration','PSO_Mean','PSO_Std', ...
    'PSO_Best','PSO_Worst','GWO_Mean','GWO_Std','GWO_Best','GWO_Worst'});
writetable(history,fullfile(outDir,'Optimization_Convergence_Statistics.csv'));
environment=table(optimization.parallelToolboxAvailable,optimization.parallelUsed, ...
    optimization.localCoreCount,optimization.optimizationDt_s, ...
    optimization.objectiveEvaluationsPerRun,optimization.optimizationLookupGridStep, ...
    optimization.objectiveVersion,nnz(optimization.cache.activeRules), ...
    'VariableNames', ...
    {'ParallelToolboxAvailable','ParallelActuallyUsed','ReportedLogicalCores', ...
    'ObjectiveTimeStep_s','ObjectiveEvaluationsPerRun','FuzzyLookupStep_zSOC', ...
    'ObjectiveVersion','PotentiallyReachableRuleCells'});
writetable(environment,fullfile(outDir,'Optimization_Execution_Environment.csv'));
end

function [bestRules, bestHistory, runSummary, parallelUsed] = run_repeated(optimizer, objective, initialRules, opt, outDir, label,cacheInfo)
n = opt.independentRuns;
runSummary = repmat(struct('seed',0,'fitness',Inf,'rules',[],'history',[], ...
    'elapsed_s',0,'expensiveSimulations',0,'cachedEvaluations',0), 1, n);
checkpointFile = fullfile(outDir,['Optimization_Checkpoint_v2_' label '.mat']);
allRunsTimer=tic;
parallelUsed=false;
numDone=0;
if opt.checkpoint && isfile(checkpointFile)
    saved=load(checkpointFile,'checkpoint');
    cp=saved.checkpoint;
    if ~isfield(cp,'signature') || ~isequaln(cp.signature,opt.signature)
        error('Optimization:IncompatibleCheckpoint', ...
            'Archive incompatible checkpoint before starting a new configuration: %s',checkpointFile);
    end
    numDone=numel(cp.runs);
    expected=opt.firstSeed+(0:numDone-1);
    assert(numDone<=n && isequal([cp.runs.seed],expected), ...
        'Invalid checkpoint seed sequence.');
    runSummary(1:numDone)=cp.runs;
    fprintf('%s resumed %d completed runs from checkpoint.\n',label,numDone);
end
for r=numDone+1:n
    runOpt=opt;
    runOpt.seed=opt.firstSeed+r-1;
    before=cacheInfo();
    timer=tic;
    [rules,history,fitness]=optimizer(objective,initialRules,runOpt);
    elapsed=toc(timer);
    after=cacheInfo();
    runSummary(r)=struct('seed',runOpt.seed,'fitness',fitness,'rules',rules, ...
        'history',history,'elapsed_s',elapsed, ...
        'expensiveSimulations',after.simulationCalls-before.simulationCalls, ...
        'cachedEvaluations',after.cacheHits-before.cacheHits);
    if opt.checkpoint
        checkpoint=struct('optimizer',label,'runs',runSummary(1:r), ...
            'population',opt.population,'iterations',opt.iterations, ...
            'evaluationsPerRun',opt.population*(opt.iterations+1),'signature',opt.signature);
        temporary=[checkpointFile '.partial'];
        save(temporary,'checkpoint','-v7');
        [saved,msg]=movefile(temporary,checkpointFile,'f');
        assert(saved,'Cannot commit checkpoint: %s',msg);
    end
    fprintf('%s run %d/%d, seed %d: J=%.12g, %.1f s, %d new simulations (%.1f min elapsed).\n', ...
        label,r,n,runOpt.seed,fitness,elapsed,runSummary(r).expensiveSimulations,toc(allRunsTimer)/60);
end
bestFitness=Inf; bestRules=initialRules; bestHistory=[];
for r=1:n
    if runSummary(r).fitness<bestFitness
        bestFitness=runSummary(r).fitness;
        bestRules=runSummary(r).rules;
        bestHistory=runSummary(r).history;
    end
end
end
