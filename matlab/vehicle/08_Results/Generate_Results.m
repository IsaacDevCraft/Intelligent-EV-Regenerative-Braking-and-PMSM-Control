function Generate_Results(results, cycle, P, optimization, cycleName, outDir)
%GENERATE_RESULTS Write metrics, raw traces, optimizer summaries, and figures.
names = string({results.Name})';
metrics = vertcat(results.Metrics);
T = struct2table(metrics);
T = addvars(T,names,'Before',1,'NewVariableNames','Strategy');
T.Cycle = repmat(string(cycleName),height(T),1);
writetable(T,fullfile(outDir,'Performance_Comparison.csv'));
save(fullfile(outDir,'Simulation_Results.mat'),'results','cycle','P','optimization','-v7.3');

if isfield(optimization,'psoRules')
    writematrix(optimization.psoRules,fullfile(outDir,'Fuzzy_PSO_Rules.csv'));
    writematrix(optimization.gwoRules,fullfile(outDir,'Fuzzy_GWO_Rules.csv'));
    Write_FIS(fullfile(outDir,'Fuzzy_PSO.fis'),'Fuzzy_PSO',optimization.psoRules,P);
    Write_FIS(fullfile(outDir,'Fuzzy_GWO.fis'),'Fuzzy_GWO',optimization.gwoRules,P);
    Optimization_Results = optimization; %#ok<NASGU>
    save(fullfile(outDir,'Optimization_Results.mat'),'Optimization_Results','-v7.3');
end
Write_FIS(fullfile(outDir,'Fuzzy_Baseline.fis'),'Fuzzy_Baseline',P.fuzzy.originalRules,P);
Plot_Comparison(results,optimization,outDir);
end
