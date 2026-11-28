function summary=Run_Complete_Research_Suite()
%RUN_COMPLETE_RESEARCH_SUITE Run training, held-out, robustness, Simulink, and reports.
% This can require several hours: 20 independent PSO and 20 independent GWO
% searches each run a 25-member, 20-iteration UDDS objective search.
root=fileparts(mfilename('fullpath'));
fprintf('Isaac Oguns | Vehicle research suite\n');
addpath(genpath(root));
outDir=fullfile(root,'08_Results','generated');
if ~exist(outDir,'dir'), mkdir(outDir); end
trainingFile=fullfile(root,'02_Driving_Cycles','UDDS.csv');
fprintf('Phase 1/7: PSO/GWO training and six-strategy UDDS run (resume enabled).\n');
training=run_project(trainingFile,'research');
fprintf('Phase 2/7: objective terms, constraint feasibility and optimizer diagnostics.\n');
diagnostics=Run_Optimization_Diagnostics(outDir,[],'both');
fprintf('Phase 3/7: held-out standard-cycle suite.\n');
heldout=Run_Standard_Cycle_Suite(0.1,outDir);
fprintf('Phase 4/7: energy, force, time-step, sensitivity, and brake constraints.\n');
engineering=Run_Engineering_Validation(outDir);
fprintf('Phase 5/7: native Simulink/MATLAB parity.\n');
parity=Run_Simulink_Parity(trainingFile,0.1,outDir);
fprintf('Phase 6/7: automated test report.\n');
report=Generate_Automated_Validation_Report(outDir);
fprintf('Phase 7/7: publication figures from completed result tables.\n');
publicationFigures=Generate_Publication_Quality_Figures(outDir);
traceFiles=Export_Cycle_Time_Series(training,heldout,outDir);
summary=struct('training',training,'diagnostics',diagnostics,'heldout',heldout,'engineering',engineering, ...
    'parity',parity,'automatedReport',report,'publicationFigures',{publicationFigures},'cycleTraceFiles',traceFiles);
save(fullfile(outDir,'Complete_Research_Suite.mat'),'summary','-v7.3');
fprintf('Complete research suite finished. Review Automated_Validation_Test_Report.csv.\n');
end
