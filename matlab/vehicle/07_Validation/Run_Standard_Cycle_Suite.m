function suite = Run_Standard_Cycle_Suite(dt, outputDir, reuseExisting)
%RUN_STANDARD_CYCLE_SUITE Run FTP75, NEDC, WLTC Class 3b, and EPA HWFET.
% UDDS is the optimization/training trace; the cycles run here are validation.
if nargin < 1 || isempty(dt), dt = 0.1; end
if nargin < 3, reuseExisting = false; end
root = fileparts(fileparts(mfilename('fullpath')));
if nargin < 2 || isempty(outputDir), outputDir = fullfile(root,'08_Results','generated'); end
if ~exist(outputDir,'dir'), mkdir(outputDir); end
cycleDir = fullfile(root,'02_Driving_Cycles');
cycleFiles = {'FTP75.csv','NEDC.csv','WLTC_Class3b.csv','HWFET.csv'};
cycleNames = {'FTP-75 full trace','NEDC','WLTC Class 3b','HWFET'};
validationClass = {'Supplementary, overlaps training UDDS', ...
    'Independent held-out profile','Independent held-out profile','Independent held-out profile'};
P = EV_Parameters();
P.sim.dt = dt;
rulesPSO = P.fuzzy.originalRules;
rulesGWO = P.fuzzy.publishedGwoRules;
optFile = fullfile(outputDir,'Optimization_Results.mat');
if isfile(optFile)
    tmp = load(optFile,'Optimization_Results');
    if isfield(tmp,'Optimization_Results')
        O = tmp.Optimization_Results;
        if isfield(O,'psoRules'), rulesPSO = O.psoRules; end
        if isfield(O,'gwoRules'), rulesGWO = O.gwoRules; end
    end
end
specs = { ...
    struct('name','Mechanical only','type','fixed','k',0,'rules',P.fuzzy.originalRules), ...
    struct('name','Conventional fixed k=0.5','type','fixed','k',0.5,'rules',P.fuzzy.originalRules), ...
    struct('name','Conventional regen-first','type','fixed','k',1,'rules',P.fuzzy.originalRules), ...
    Build_Fuzzy_Controller('baseline',P), ...
    Build_Fuzzy_Controller('pso_optimized',P,rulesPSO), ...
    Build_Fuzzy_Controller('gwo_optimized',P,rulesGWO)};
previous = [];
savedPath=fullfile(outputDir,'Heldout_Cycle_Results.mat');
if reuseExisting && isfile(savedPath)
    saved=load(savedPath,'suite','P','specs');
    if isequaln(saved.P,P) && isequaln(saved.specs,specs), previous=saved.suite; end
end
rows = {};
suite = struct('cycleNames',{cycleNames},'cycleFiles',{cycleFiles}, ...
    'dt_s',dt,'strategyNames',{cellfun(@(s)s.name,specs,'UniformOutput',false)}, ...
    'cycles',struct(),'traces',struct());
for c = 1:numel(cycleFiles)
    cycle = Load_Drive_Cycle(fullfile(cycleDir,cycleFiles{c}));
    field = matlab.lang.makeValidName(cycleNames{c});
    suite.cycles.(field) = cycle;
    suite.traces.(field) = cell(1,numel(specs));
    canReuse=~isempty(previous) && isfield(previous.traces,field) && ...
        isequal(previous.cycles.(field).time_s,cycle.time_s) && ...
        isequal(previous.cycles.(field).speed_kmh,cycle.speed_kmh);
    if canReuse, fprintf('Reused six saved simulations on %s.\n',cycleNames{c}); end
    for k = 1:numel(specs)
        if canReuse
            tr=previous.traces.(field){k};
        else
            tr=EV_Simulate(cycle,P,specs{k});
        end
        suite.traces.(field){k} = tr;
        m = tr.metrics;
        active = 1:(numel(tr.time_s)-1);
        brake = active(tr.brakeActual_N(active)>0);
        drive = active(tr.tractionForce_N(active)>0);
        shaftPower = tr.motorTorque_Nm.*tr.motorSpeed_rpm*(2*pi/60);
        peakRegenShaftPower = max([0;shaftPower(brake)]);
        peakDriveShaftPower = max([0;shaftPower(drive)]);
        peakChargePower = max([0;tr.batteryPower_W(active)]);
        peakDischarge = max([0;-tr.batteryCurrent_A(active)]);
        unmetBrake = max([0;tr.brakeDemand_N(active)-tr.brakeActual_N(active)]);
        rows(end+1,:) = {cycleNames{c},validationClass{c},cycle.time_s(end),cycle.distance_km, ...
            max(cycle.speed_kmh),specs{k}.name,m.SpeedRMSE_kmh, ...
            m.RecoveredEnergy_kWh,m.StoredEnergy_kWh,m.EnergyConsumption_WhPerKm, ...
            m.RecoveryEfficiency_pct,m.FinalSOC_pct,m.ConstraintViolations, ...
            m.InfeasibleSamples,m.PeakChargeCurrent_A,NaN,NaN,0, ...
            m.ECEViolations,m.MotorViolations,m.CurrentViolations,m.SOCViolations, ...
            peakRegenShaftPower,peakDriveShaftPower,peakChargePower,peakDischarge, ...
            unmetBrake,m.Distance_km,100*(m.Distance_km-cycle.distance_km)/cycle.distance_km}; %#ok<AGROW>
    end
    if ~canReuse, fprintf('Executed six simulations on %s.\n',cycleNames{c}); end
end
T = cell2table(rows,'VariableNames',{'Cycle','ValidationClass','Duration_s','ReferenceDistance_km', ...
    'ReferenceMaxSpeed_kmh','Strategy','SpeedRMSE_kmh','RecoveredEnergy_kWh', ...
    'StoredEnergy_kWh','NetEnergyConsumption_WhPerKm','RecoveryEfficiency_pct', ...
    'FinalSOC_pct','ConstraintViolations','InfeasibleSamples','PeakChargeCurrent_A', ...
    'StoppingDistance_m','StoppingTime_s','StoppingEvents','ECEViolations', ...
    'MotorViolations','CurrentViolations','SOCViolations','PeakRegenShaftPower_W', ...
    'PeakDriveShaftPower_W','PeakChargePower_W','PeakDischargeCurrent_A', ...
    'MaximumUnmetBrakeForce_N','AchievedDistance_km','AchievedDistanceError_pct'});
T.Cycle=string(T.Cycle); T.Strategy=string(T.Strategy);
writetable(T,fullfile(outputDir,'Heldout_Cycle_Comparison.csv'));
suite.comparison = T;
save(fullfile(outputDir,'Heldout_Cycle_Results.mat'),'suite','P','specs','-v7.3');
plot_suite(suite,outputDir);
fprintf('Held-out cycle validation complete: %d cycles, %d strategies, dt %.3g s.\n', ...
    numel(cycleFiles),numel(specs),dt);
end

function plot_suite(suite,outDir)
colors = lines(6);
cycleFields = fieldnames(suite.cycles);
for c = 1:numel(cycleFields)
    field = cycleFields{c}; cycle = suite.cycles.(field); traces = suite.traces.(field);
    f = figure('Visible','off','Color','w'); tiledlayout(2,1);
    nexttile; plot(cycle.time_s,cycle.speed_kmh,'k--','LineWidth',1.4); hold on
    for k = 1:6, tr=traces{k}; plot(tr.time_s,tr.speed_mps*3.6,'Color',colors(k,:)); end
    ylabel('Speed (km/h)'); grid on; title(strrep(field,'_',' '));
    legend(["Reference",string(suite.strategyNames)],'Location','eastoutside');
    nexttile; hold on
    for k = 1:6, tr=traces{k}; plot(tr.time_s,100*tr.SOC,'Color',colors(k,:)); end
    xlabel('Time (s)'); ylabel('SOC (%)'); grid on
    exportgraphics(f,fullfile(outDir,['Heldout_' field '_Tracking.png']),'Resolution',300); close(f);
    if strcmp(field,'HWFET')
        compare=repmat(struct('Name','','Trace',struct(),'Metrics',struct()),1,numel(traces));
        for k=1:numel(compare)
            compare(k)=struct('Name',suite.strategyNames{k},'Trace',traces{k},'Metrics',traces{k}.metrics);
        end
        figureDir=fullfile(outDir,'HWFET_Figures');
        if ~isfolder(figureDir), mkdir(figureDir); end
        Plot_Comparison(compare,struct(),figureDir);
    end
end
T = suite.comparison;
metrics = {'NetEnergyConsumption_WhPerKm','RecoveredEnergy_kWh','SpeedRMSE_kmh'};
labels = {'Net battery energy (Wh/km)','Recovered energy (kWh)','Speed RMSE (km/h)'};
for q=1:numel(metrics)
    f=figure('Visible','off','Color','w');
    M=nan(6,numel(suite.cycleNames));
    for c=1:numel(suite.cycleNames)
        ix=T.Cycle==suite.cycleNames{c}; vals=T.(metrics{q})(ix); M(:,c)=vals;
    end
    bar(M); grid on; ylabel(labels{q});
    set(gca,'XTickLabel',suite.strategyNames,'XTickLabelRotation',25);
    legend(suite.cycleNames,'Location','best');
    exportgraphics(f,fullfile(outDir,['Heldout_' metrics{q} '.png']),'Resolution',300); close(f);
end
end
