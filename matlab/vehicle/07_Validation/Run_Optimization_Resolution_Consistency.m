function T=Run_Optimization_Resolution_Consistency(outputFile,outputDir)
%RUN_OPTIMIZATION_RESOLUTION_CONSISTENCY Compare coarse and fine lookup grids.
root=fileparts(fileparts(mfilename('fullpath')));
if nargin<2 || isempty(outputDir), outputDir=fullfile(root,'08_Results','generated'); end
if nargin<1 || isempty(outputFile)
    outputFile=fullfile(root,'08_Results','generated','Optimization_Resolution_Consistency.csv');
end
P=EV_Parameters(); P.sim.dt=0.1;
cycle=Load_Drive_Cycle(fullfile(root,'02_Driving_Cycles','UDDS.csv'));
opt=load(fullfile(outputDir,'Optimization_Results.mat'),'Optimization_Results');
O=opt.Optimization_Results;
controllers={ ...
    Build_Fuzzy_Controller('baseline',P), ...
    Build_Fuzzy_Controller('pso_optimized',P,O.psoRules), ...
    Build_Fuzzy_Controller('gwo_optimized',P,O.gwoRules)};
rows={};
for k=1:numel(controllers)
    coarse=Prepare_Fuzzy_Controller(controllers{k},P,0.01,0.01);
    fine=Prepare_Fuzzy_Controller(controllers{k},P,0.0025,0.0025);
    coarseTrace=EV_Simulate(cycle,P,coarse);
    fineTrace=EV_Simulate(cycle,P,fine);
    Jcoarse=Fitness_Function(coarseTrace,P); Jfine=Fitness_Function(fineTrace,P);
    rows(end+1,:)={controllers{k}.name,Jcoarse,Jfine,abs(Jfine-Jcoarse), ...
        100*abs(Jfine-Jcoarse)/max(abs(Jfine),eps), ...
        coarseTrace.metrics.RecoveredEnergy_kWh,fineTrace.metrics.RecoveredEnergy_kWh, ...
        coarseTrace.metrics.SpeedRMSE_kmh,fineTrace.metrics.SpeedRMSE_kmh}; %#ok<AGROW>
end
T=cell2table(rows,'VariableNames',{'Controller','ObjectiveAt001','ObjectiveAt00025', ...
    'AbsoluteObjectiveDifference','ObjectiveDifference_pct','EnergyAt001_kWh', ...
    'EnergyAt00025_kWh','SpeedRMSEAt001_kmh','SpeedRMSEAt00025_kmh'});
T.Cycle=repmat("UDDS",height(T),1); T.TimeStep_s=repmat(P.sim.dt,height(T),1);
T.CoarseLookupStep_zSOC=repmat(0.01,height(T),1);
T.FineLookupStep_zSOC=repmat(0.0025,height(T),1);
writetable(T,outputFile);
end
