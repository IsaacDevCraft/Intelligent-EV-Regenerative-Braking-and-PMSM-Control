function T = Run_Simulink_Parity(cycleFile,dt,outputDir)
%RUN_SIMULINK_PARITY Execute the native model and compare it to EV_Simulate.
if nargin<1 || isempty(cycleFile)
    root=fileparts(fileparts(mfilename('fullpath')));
    cycleFile=fullfile(root,'02_Driving_Cycles','UDDS.csv');
else
    root=fileparts(fileparts(mfilename('fullpath')));
end
if nargin<2 || isempty(dt), dt=0.1; end
if nargin<3 || isempty(outputDir), outputDir=fullfile(root,'08_Results','generated'); end
if ~exist(outputDir,'dir'), mkdir(outputDir); end
addpath(genpath(root));
cycle=Load_Drive_Cycle(cycleFile); P=EV_Parameters(); P.sim.dt=dt;
Build_Simulink_Model(true,cycle,dt,outputDir);
loaded=load(fullfile(outputDir,'Simulink_Results.mat'),'simOutput');
simOutput=loaded.simOutput;
rulesPSO=P.fuzzy.originalRules; rulesGWO=P.fuzzy.publishedGwoRules;
optPath=fullfile(outputDir,'Optimization_Results.mat');
if isfile(optPath)
    tmp=load(optPath,'Optimization_Results');
    if isfield(tmp,'Optimization_Results')
        O=tmp.Optimization_Results;
        if isfield(O,'psoRules'), rulesPSO=O.psoRules; end
        if isfield(O,'gwoRules'), rulesGWO=O.gwoRules; end
    end
end
specs={ ...
    struct('name','Mechanical only','type','fixed','k',0,'rules',P.fuzzy.originalRules), ...
    struct('name','Conventional fixed k=0.5','type','fixed','k',0.5,'rules',P.fuzzy.originalRules), ...
    struct('name','Conventional regen-first','type','fixed','k',1,'rules',P.fuzzy.originalRules), ...
    Build_Fuzzy_Controller('baseline',P), ...
    Build_Fuzzy_Controller('pso_optimized',P,rulesPSO), ...
    Build_Fuzzy_Controller('gwo_optimized',P,rulesGWO)};
signals={'VehicleSpeed_mps','BatterySOC','Acceleration_mps2','MotorTorque_Nm', ...
    'MotorSpeed_rpm','RegenerativeForce_N','FrontFrictionForce_N','RearFrictionForce_N', ...
    'BrakeDemand_N','BatteryCurrent_A','RecoveredElectricalPower_W'};
fields={'speed_mps','SOC','acceleration_mps2','motorTorque_Nm', ...
    'motorSpeed_rpm','regenForce_N','frontMechanicalForce_N','rearMechanicalForce_N', ...
    'brakeDemand_N','batteryCurrent_A','regenPower_W'};
rows={};
for k=1:6
    tr=EV_Simulate(cycle,P,specs{k});
    sout=simOutput.simAll{k};
    for q=1:numel(signals)
        ts=sout.get(['sim_' signals{q}]);
        if isa(ts,'timeseries')
            ys=ts.Data(:); tsim=ts.Time(:);
        elseif isstruct(ts) && isfield(ts,'signals')
            ys=ts.signals.values(:); tsim=ts.time(:);
        else
            error('Unexpected To Workspace format for signal %s.',signals{q});
        end
        ym=tr.(fields{q});
        ym=ym(:);
        assert(numel(ys)==numel(ym) && numel(tsim)==numel(tr.time_s) && ...
            all(abs(tsim-tr.time_s(:))<=1e-7), ...
            'Parity sample times or counts differ for %s (%s).',specs{k}.name,signals{q});
        % State channels have a valid terminal sample. For interval channels
        % MATLAB copies the previous interval while Simulink computes the
        % value at StopTime, so compare just the executed intervals.
        n=numel(ys)-(q>2);
        err=abs(ys(1:n)-ym(1:n));
        rows(end+1,:)={specs{k}.name,signals{q},n,max(err), ...
            sqrt(mean(err.^2)),max(tsim),max(tr.time_s),q>2}; %#ok<AGROW>
    end
end
T=cell2table(rows,'VariableNames',{'Strategy','Signal','ComparedSamples', ...
    'MaximumAbsoluteDifference','RMSError','SimulinkFinalTime_s','MATLABFinalTime_s', ...
    'TerminalIntervalSentinelExcluded'});
writetable(T,fullfile(outputDir,'Simulink_MATLAB_Parity.csv'));
save(fullfile(outputDir,'Simulink_MATLAB_Parity.mat'),'T','simOutput','cycle','P','-v7.3');
end
