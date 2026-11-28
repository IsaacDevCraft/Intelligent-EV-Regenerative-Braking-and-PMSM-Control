function summary=Run_Portfolio_Validation(reuseCompleted)
%RUN_PORTFOLIO_VALIDATION Audit saved research results and native model behavior.
% Run the complete research suite first for a fresh project. Pass false to
% repeat the native WLTC/HWFET simulations. The original search checkpoints
% and verified MATLAB cycle traces are reused by default.
if nargin<1, reuseCompleted=true; end
root=fileparts(mfilename('fullpath'));
fprintf('Isaac Oguns | Vehicle validation\n');
setup_project;
outputDir=fullfile(root,'08_Results','generated');
summaryFile=fullfile(outputDir,'Complete_Research_Suite.mat');
if ~isfile(summaryFile)
    error('Complete Research Suite data are required. Run Run_Complete_Research_Suite first.');
end
saved=load(summaryFile,'summary');
summary=saved.summary;
if ~isfield(summary.heldout.traces,'HWFET')
    summary.heldout=Run_Standard_Cycle_Suite(0.1,outputDir,reuseCompleted);
end
summary.engineering.cycleTraceAudit=Run_Standard_Cycle_Trace_Audit( ...
    fullfile(outputDir,'Standard_Cycle_Trace_Audit.csv'));
O=load(fullfile(outputDir,'Optimization_Results.mat'),'Optimization_Results');
R=O.Optimization_Results;
P=EV_Parameters();
Write_FIS(fullfile(outputDir,'Fuzzy_Baseline.fis'),'Fuzzy_Baseline',P.fuzzy.originalRules,P);
Write_FIS(fullfile(outputDir,'Fuzzy_PSO.fis'),'Fuzzy_PSO',R.psoRules,P);
Write_FIS(fullfile(outputDir,'Fuzzy_GWO.fis'),'Fuzzy_GWO',R.gwoRules,P);
summary.equipment=Run_Cycle_Equipment_Constraints(outputDir);
summary.energy=Run_Full_Energy_Balance(outputDir);
summary.optimizerIntegrity=Run_Optimizer_Result_Integrity(outputDir);
summary.portfolioSensitivity=Run_Portfolio_Sensitivity(outputDir);
parityFile=fullfile(outputDir,'Simulink_Additional_Cycle_Parity.mat');
summary.additionalParity=[];
if reuseCompleted && isfile(parityFile)
    native=load(parityFile,'checks');
    if height(native.checks)==132
        summary.additionalParity=native.checks;
    end
end
if isempty(summary.additionalParity)
    summary.additionalParity=Run_Additional_Simulink_Parity(outputDir);
end
traceFiles=fullfile(outputDir,'cycle_traces',{'UDDS.csv','FTP_75FullTrace.csv', ...
    'NEDC.csv','WLTCClass3b.csv','HWFET.csv'});
if ~all(isfile(traceFiles))
    summary.cycleTraceFiles=Export_Cycle_Time_Series(summary.training,summary.heldout,outputDir);
end
summary.automatedReport=Generate_Automated_Validation_Report(outputDir);
save(summaryFile,'summary','-v7.3');
fprintf('Portfolio audits saved to %s. Check Automated_Validation_Test_Report.csv.\n',outputDir);
end
