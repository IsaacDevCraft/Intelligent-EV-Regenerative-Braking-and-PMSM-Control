function T=Run_Portfolio_Sensitivity(outputDir)
%RUN_PORTFOLIO_SENSITIVITY Compare all six strategies on matched UDDS sweeps.
% Single-factor perturbations are isolated from the saved production setup.
root=fileparts(fileparts(mfilename('fullpath')));
if nargin<1 || isempty(outputDir), outputDir=fullfile(root,'08_Results','generated'); end
base=load(fullfile(outputDir,'Simulation_Results.mat'),'cycle','P','results');
caseNames=["Mass","Initial SOC","Charge ceiling"];
scenarios={[1750 1950 2150],[0.40 0.70 0.85 0.90],[10 20 30 60]};
rows=cell(0,10);
for k=1:3
    for value=scenarios{k}
        P=base.P;
        switch k
            case 1, P.vehicle.m=value;
            case 2, P.battery.SOC0=value;
            case 3, P.battery.PchargeMax=value*1000;
        end
        nominal=isequaln(P,base.P);
        for i=1:6
            controller=base.results(i).Trace.controller;
            if nominal
                trace=base.results(i).Trace;
                reused=true;
            elseif i==6 && isequal(controller.rules,base.results(5).Trace.controller.rules)
                trace=prior;
                reused=true;
            else
                trace=EV_Simulate(base.cycle,P,controller);
                reused=false;
            end
            prior=trace;
            m=trace.metrics;
            rows(end+1,:)={caseNames(k),value,string(base.results(i).Name), ...
                m.RecoveredEnergy_kWh,m.EnergyConsumption_WhPerKm,m.FinalSOC_pct, ...
                max([0;trace.batteryPower_W])/1000,m.InfeasibleSamples,m.ConstraintViolations,reused}; %#ok<AGROW>
        end
    end
    fprintf('Completed matched UDDS sensitivity for %s.\n',caseNames(k));
end
T=cell2table(rows,'VariableNames',{'Factor','Value','Strategy','RecoveredEnergy_kWh', ...
    'EnergyConsumption_WhPerKm','FinalSOC_pct','PeakChargePower_kW','InfeasibleSamples', ...
    'ConstraintViolations','TraceReused'});
writetable(T,fullfile(outputDir,'Portfolio_UDDS_Sensitivity.csv'));
save(fullfile(outputDir,'Portfolio_UDDS_Sensitivity.mat'),'T');

f=figure('Visible','off','Color','w','Position',[100 100 1120 660]);
tiledlayout(2,3,'TileSpacing','compact','Padding','compact');
units=["Vehicle mass (kg)","Initial battery SOC","Charge ceiling (kW)"];
strategyLabels=["Friction only","Fixed 0.5","Regen-first","Baseline fuzzy","PSO/GWO fuzzy"];
for metric=1:2
    for k=1:3
        ax=nexttile; hold(ax,'on'); grid(ax,'on');
        for i=1:5
            mask=T.Factor==caseNames(k) & T.Strategy==string(base.results(i).Name);
            if metric==1, y=T.RecoveredEnergy_kWh(mask);
            else, y=T.EnergyConsumption_WhPerKm(mask); end
            plot(ax,T.Value(mask),y,'-o','LineWidth',1.15,'MarkerSize',4);
        end
        xlabel(ax,units(k));
        if metric==1, ylabel(ax,'Recovered energy (kWh)');
        else, ylabel(ax,'Net battery use (Wh/km)'); end
        if metric==1 && k==1, legend(ax,strategyLabels,'Location','best'); end
    end
end
sgtitle('Matched UDDS sensitivity. Each case varies one input.');
exportgraphics(f,fullfile(outputDir,'Portfolio_UDDS_Sensitivity.png'),'Resolution',300);
exportgraphics(f,fullfile(outputDir,'Portfolio_UDDS_Sensitivity.pdf'),'ContentType','vector');
close(f);
end
