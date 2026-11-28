function Plot_Comparison(results, optimization, outDir)
%PLOT_COMPARISON Save the core speed, SOC, energy, torque, and convergence plots.
colors = lines(numel(results));

f = figure('Visible','off','Color','w','Position',[100 100 1050 520]);
layout = tiledlayout(2,1,'TileSpacing','compact');
tr0 = results(1).Trace;
nexttile; hold on
for i = 1:numel(results)
    tr = results(i).Trace;
    plot(tr.time_s,tr.speed_mps*3.6,'Color',colors(i,:),'LineWidth',1.0);
end
plot(tr0.time_s,tr0.referenceSpeed_mps*3.6,'k--','LineWidth',1.1);
ylabel('Speed (km/h)'); grid on
title('Reference and actual vehicle speed');
legend([string({results.Name}),"Reference"],'Location','eastoutside');
nexttile; hold on
for i = 1:numel(results)
    tr = results(i).Trace;
    plot(tr.time_s,(tr.speed_mps-tr.referenceSpeed_mps)*3.6, ...
        'Color',colors(i,:),'LineWidth',1.0);
end
yline(0,'k:'); ylabel('Actual minus target (km/h)'); grid on
xlabel(layout,'Time (s)');
exportgraphics(f,fullfile(outDir,'Speed_Tracking.png'),'Resolution',300); close(f);

f = figure('Visible','off','Color','w','Position',[100 100 950 440]); hold on
for i = 1:numel(results)
    tr = results(i).Trace;
    plot(tr.time_s,100*tr.SOC,'Color',colors(i,:),'LineWidth',1.1);
end
xlabel('Time (s)'); ylabel('Battery SOC (%)'); grid on
title('Battery state of charge'); legend(string({results.Name}),'Location','best');
exportgraphics(f,fullfile(outDir,'Battery_SOC.png'),'Resolution',300); close(f);

f = figure('Visible','off','Color','w','Position',[100 100 950 440]); hold on
for i = 1:numel(results)
    tr = results(i).Trace;
    plot(tr.time_s,tr.cumulativeRegenEnergy_kWh,'Color',colors(i,:),'LineWidth',1.1);
end
xlabel('Time (s)'); ylabel('Recovered energy (kWh)'); grid on
title('Cumulative regenerative energy'); legend(string({results.Name}),'Location','best');
exportgraphics(f,fullfile(outDir,'Recovered_Energy.png'),'Resolution',300); close(f);

f = figure('Visible','off','Color','w'); hold on
for i = 1:numel(results)
    tr = results(i).Trace;
    plot(tr.time_s,tr.motorTorque_Nm,'Color',colors(i,:),'LineWidth',1.0);
end
xlabel('Time (s)'); ylabel('Motor torque (Nm)'); grid on
title('Motor torque by strategy'); legend(string({results.Name}),'Location','best');
exportgraphics(f,fullfile(outDir,'Motor_Torque.png'),'Resolution',300); close(f);

f=figure('Visible','off','Color','w','Position',[100 100 1050 690]);
tl=tiledlayout(3,2,'TileSpacing','compact');
for i=1:numel(results)
    tr=results(i).Trace; nexttile; hold on
    plot(tr.time_s,tr.regenerativeWheelTorque_Nm,'LineWidth',1.0);
    plot(tr.time_s,tr.frontFrictionTorque_Nm,'LineWidth',0.9);
    plot(tr.time_s,tr.rearFrictionTorque_Nm,'LineWidth',0.9);
    title(results(i).Name,'Interpreter','none'); ylabel('Wheel brake torque (Nm)'); grid on
    if i==1, legend('Regenerative','Front friction','Rear friction','Location','best'); end
end
xlabel(tl,'Time (s)');
exportgraphics(f,fullfile(outDir,'Braking_Torque_Distribution.png'),'Resolution',300); close(f);

f=figure('Visible','off','Color','w','Position',[100 100 1100 490]);
labels=string({results.Name});
labels=replace(labels,["Conventional fixed k=0.5","Conventional regen-first", ...
    "Mamdani fuzzy baseline","PSO-optimized fuzzy","GWO-optimized fuzzy"], ...
    ["Fixed k=0.5","Regen first","Fuzzy baseline","PSO fuzzy","GWO fuzzy"]);
values=vertcat(results.Metrics);
tiledlayout(1,3,'TileSpacing','compact');
nexttile; bar([values.RecoveredEnergy_kWh]'); grid on
set(gca,'XTick',1:numel(results),'XTickLabel',labels,'XTickLabelRotation',25);
ylabel('Recovered energy (kWh)'); title('Cycle recovered energy');
nexttile; bar([values.NetBatteryEnergy_kWh]'); grid on
set(gca,'XTick',1:numel(results),'XTickLabel',labels,'XTickLabelRotation',25);
ylabel('Net energy (kWh)'); title('Total battery consumption');
nexttile; bar([values.EnergyConsumption_WhPerKm]'); grid on
set(gca,'XTick',1:numel(results),'XTickLabel',labels,'XTickLabelRotation',25);
ylabel('Net battery use (Wh/km)'); title('Consumption per distance');
exportgraphics(f,fullfile(outDir,'Energy_Comparison.png'),'Resolution',300); close(f);

f=figure('Visible','off','Color','w','Position',[100 100 800 420]);
bar([values.RecoveryEfficiency_pct]'); grid on
set(gca,'XTick',1:numel(results),'XTickLabel',labels,'XTickLabelRotation',25);
ylabel('Stored energy / wheel braking energy (%)'); title('Energy recovery efficiency');
exportgraphics(f,fullfile(outDir,'Recovery_Efficiency.png'),'Resolution',300); close(f);

if isfield(optimization,'psoHistory')
    f = figure('Visible','off','Color','w');
    if isfield(optimization,'psoRuns') && numel(optimization.psoRuns)>1
        ph=horzcat(optimization.psoRuns.history).';
        gh=horzcat(optimization.gwoRuns.history).';
        pm=mean(ph,1); gm=mean(gh,1);
        plot(0:numel(pm)-1,pm,'LineWidth',1.5); hold on
        plot(0:numel(gm)-1,gm,'LineWidth',1.5);
        x=0:numel(pm)-1; ps=std(ph,0,1); gs=std(gh,0,1);
        fill([x fliplr(x)],[pm-ps fliplr(pm+ps)],[0.2 0.45 0.8], ...
            'FaceAlpha',0.12,'EdgeColor','none','HandleVisibility','off'); hold on
        fill([x fliplr(x)],[gm-gs fliplr(gm+gs)],[0.9 0.35 0.2], ...
            'FaceAlpha',0.12,'EdgeColor','none','HandleVisibility','off');
    else
        plot(0:numel(optimization.psoHistory)-1,optimization.psoHistory,'LineWidth',1.5); hold on
        plot(0:numel(optimization.gwoHistory)-1,optimization.gwoHistory,'LineWidth',1.5);
    end
    xlabel('Iteration'); ylabel('Best normalized objective'); grid on
    title('PSO and GWO convergence'); legend('PSO','GWO','Location','best');
    exportgraphics(f,fullfile(outDir,'Optimizer_Convergence.png'),'Resolution',300); close(f);
end
end
