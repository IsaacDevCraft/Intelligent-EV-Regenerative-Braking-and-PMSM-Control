function [T,fig]=FOC_ValidateDashboard(outDir)
%FOC_VALIDATEDASHBOARD Open the saved results and exercise every scenario.
root=setup_phase2();
if nargin<1 || isempty(outDir), outDir=fullfile(root,'results_protection'); end
matPath=fullfile(outDir,'Protection_Results.mat');
saved=load(matPath,'dashboardCases');
fig=FOC_ProtectionDashboard(matPath);
selector=findobj(fig,'Tag','ScenarioSelector');
tags=["TorquePlot","CurrentPlot","DCLinkPlot","PowerPlot","FaultModePlot", ...
    "SynchronizationPlot"];
assert(isscalar(selector) && numel(selector.ItemsData)==numel(saved.dashboardCases), ...
    'FOC:DashboardCases','Dashboard did not display the packaged scenarios.');
passed=false(numel(saved.dashboardCases),1);
labels=strings(size(passed));
plots=zeros(size(passed));
for k=1:numel(saved.dashboardCases)
    selector.Value=k;
    selector.ValueChangedFcn([],[]);
    drawnow;
    labels(k)=string(saved.dashboardCases(k).Name);
    for name=tags
        ax=findobj(fig,'Tag',name);
        if isscalar(ax)
            % The protection-mode staircase is hidden from the legend.
            hasData=~isempty(findall(ax,'Type','line')) || ~isempty(findall(ax,'Type','stair'));
            if hasData, plots(k)=plots(k)+1; end
        end
    end
    passed(k)=plots(k)==numel(tags);
end
T=table(labels,plots,passed,'VariableNames',{'Scenario','PopulatedCharts','Pass'});
writetable(T,fullfile(outDir,'Dashboard_Smoke_Test.csv'));
assert(all(passed),'FOC:DashboardPlot','A scenario did not populate all six charts.');
selected=find(labels=="Recovery_Switching",1);
if ~isempty(selected)
    selector.Value=selected;
    selector.ValueChangedFcn([],[]);
    drawnow;
end
disp(T);
end
