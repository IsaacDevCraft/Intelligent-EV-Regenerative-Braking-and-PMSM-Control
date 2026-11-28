function files = Generate_Publication_Quality_Figures(outputDir)
%GENERATE_PUBLICATION_QUALITY_FIGURES Build robustness and stop result plots.
if nargin<1 || isempty(outputDir)
    root=fileparts(fileparts(mfilename('fullpath')));
    outputDir=fullfile(root,'08_Results','generated');
end
files={};
brakeFile=fullfile(outputDir,'Braking_Constraint_Tests.csv');
if isfile(brakeFile)
    B=readtable(brakeFile,'TextType','string');
    isolated=B(B.Scenario=="isolated_stop",:);
    speeds=unique(isolated.StartSpeed_kmh); decels=unique(isolated.RequestedDecel_g);
    stats=nan(numel(decels),numel(speeds),2,3); % decel x speed x metric x statistic
    for d=1:numel(decels)
        for v=1:numel(speeds)
            rows=isolated.RequestedDecel_g==decels(d) & isolated.StartSpeed_kmh==speeds(v);
            dist=isolated.StoppingDistance_m(rows); tm=isolated.StoppingTime_s(rows);
            stats(d,v,1,:)=reshape([mean(dist,'omitnan') min(dist,[],'omitnan') ...
                max(dist,[],'omitnan')],1,1,1,3);
            stats(d,v,2,:)=reshape([mean(tm,'omitnan') min(tm,[],'omitnan') ...
                max(tm,[],'omitnan')],1,1,1,3);
        end
    end
    f=figure('Visible','off','Color','w','Position',[100 100 980 420]);
    tiledlayout(1,2,'TileSpacing','compact');
    labels=compose('Requested %.1f g',decels);
    for q=1:2
        nexttile; hold on; grid on
        for d=1:numel(decels)
            y=squeeze(stats(d,:,q,1));
            low=y-squeeze(stats(d,:,q,2)); high=squeeze(stats(d,:,q,3))-y;
            errorbar(speeds,y(:),low(:),high(:),'-o','LineWidth',1.3,'MarkerSize',5);
        end
        xlabel('Initial speed (km/h)');
        if q==1, ylabel('Stopping distance (m)'); else, ylabel('Stopping time (s)'); end
        legend(labels,'Location','best');
    end
    sgtitle('Isolated stops: strategy mean and minimum to maximum');
    exportgraphics(f,fullfile(outputDir,'Stopping_Distance_Time.png'),'Resolution',300);
    exportgraphics(f,fullfile(outputDir,'Stopping_Distance_Time.pdf'),'ContentType','vector'); close(f);
    files(end+1:end+2)={fullfile(outputDir,'Stopping_Distance_Time.png'), ...
        fullfile(outputDir,'Stopping_Distance_Time.pdf')};

    emergency=B(B.Scenario=="emergency_adhesion",:);
    strategies=unique(emergency.Strategy,'stable'); mus=unique(emergency.Adhesion_mu);
    f=figure('Visible','off','Color','w','Position',[100 100 980 420]);
    tiledlayout(1,2,'TileSpacing','compact');
    nexttile; hold on; grid on
    for k=1:numel(strategies)
        rows=emergency.Strategy==strategies(k);
        plot(emergency.Adhesion_mu(rows),emergency.BrakeDemandSatisfied_pct(rows),'-o','LineWidth',1.1);
    end
    xlabel('Road adhesion coefficient, mu'); ylabel('Demand satisfied (%)');
    ylim([0 102]); legend(strategies,'Location','best');
    nexttile; hold on; grid on
    for k=1:numel(strategies)
        rows=emergency.Strategy==strategies(k);
        plot(emergency.Adhesion_mu(rows),emergency.StoppingDistance_m(rows),'-o','LineWidth',1.1);
    end
    xlabel('Road adhesion coefficient, mu'); ylabel('Stopping distance (m)');
    sgtitle('Emergency stop response at 100 km/h, 0.8 g request');
    exportgraphics(f,fullfile(outputDir,'Emergency_Adhesion_Robustness.png'),'Resolution',300);
    exportgraphics(f,fullfile(outputDir,'Emergency_Adhesion_Robustness.pdf'),'ContentType','vector'); close(f);
    files(end+1:end+2)={fullfile(outputDir,'Emergency_Adhesion_Robustness.png'), ...
        fullfile(outputDir,'Emergency_Adhesion_Robustness.pdf')};
end

sensitivityFile=fullfile(outputDir,'Sensitivity_Analysis.csv');
if isfile(sensitivityFile)
    S=readtable(sensitivityFile,'TextType','string');
    categories=["mass_kg","adhesion_mu","initial_SOC","grade_pct", ...
        "motor_efficiency","charge_limit_kW"];
    titles=["Vehicle mass","Road adhesion","Initial battery SOC", ...
        "Road grade","Motor efficiency","Charge power limit"];
    inputs=["Mass (kg)","Adhesion coefficient","Initial SOC (fraction)", ...
        "Grade (%)","Motor efficiency (fraction)","Charge limit (kW)"];
    f=figure('Visible','off','Color','w','Position',[100 100 1050 650]);
    tiledlayout(2,3,'TileSpacing','compact');
    for k=1:numel(categories)
        nexttile; rows=S.Scenario==categories(k); X=S.Value(rows); Y=S.RecoveredEnergy_kWh(rows);
        [X,ix]=sort(X); Y=Y(ix); plot(X,Y,'-o','LineWidth',1.3,'MarkerSize',5);
        grid on; xlabel(inputs(k)); ylabel('Recovered energy (kWh)'); title(titles(k));
    end
    sgtitle('Sensitivity of recovered energy to modeled inputs');
    exportgraphics(f,fullfile(outputDir,'Sensitivity_Recovery_Energy.png'),'Resolution',300);
    exportgraphics(f,fullfile(outputDir,'Sensitivity_Recovery_Energy.pdf'),'ContentType','vector'); close(f);
    files(end+1:end+2)={fullfile(outputDir,'Sensitivity_Recovery_Energy.png'), ...
        fullfile(outputDir,'Sensitivity_Recovery_Energy.pdf')};

    f=figure('Visible','off','Color','w','Position',[100 100 1100 680]);
    tiledlayout(2,3,'TileSpacing','compact');
    for k=1:numel(categories)
        nexttile; rows=S.Scenario==categories(k);
        [X,ix]=sort(S.Value(rows)); E=S.WhPerKm(rows); R=S.SpeedRMSE_kmh(rows);
        yyaxis left; plot(X,E(ix),'-o','LineWidth',1.3); ylabel('Net use (Wh/km)');
        yyaxis right; plot(X,R(ix),'--s','LineWidth',1.3); ylabel('Speed RMSE (km/h)');
        title(titles(k)); xlabel(inputs(k)); grid on;
    end
    sgtitle('Energy use and tracking sensitivity across parameter sweeps');
    exportgraphics(f,fullfile(outputDir,'Sensitivity_Use_Tracking.png'),'Resolution',300);
    exportgraphics(f,fullfile(outputDir,'Sensitivity_Use_Tracking.pdf'),'ContentType','vector'); close(f);
    files(end+1:end+2)={fullfile(outputDir,'Sensitivity_Use_Tracking.png'), ...
        fullfile(outputDir,'Sensitivity_Use_Tracking.pdf')};
end

convergenceFile=fullfile(outputDir,'Optimization_Convergence_Statistics.csv');
if isfile(convergenceFile)
    C=readtable(convergenceFile);
    x=C.Iteration; f=figure('Visible','off','Color','w','Position',[100 100 850 480]); hold on; grid on
    fill([x;flipud(x)],[C.PSO_Mean-C.PSO_Std;flipud(C.PSO_Mean+C.PSO_Std)], ...
        [0.2 0.45 0.8],'FaceAlpha',0.16,'EdgeColor','none');
    fill([x;flipud(x)],[C.GWO_Mean-C.GWO_Std;flipud(C.GWO_Mean+C.GWO_Std)], ...
        [0.9 0.35 0.2],'FaceAlpha',0.16,'EdgeColor','none');
    plot(x,C.PSO_Mean,'-','LineWidth',1.6); plot(x,C.GWO_Mean,'-','LineWidth',1.6);
    plot(x,C.PSO_Best,'--','LineWidth',1.0); plot(x,C.GWO_Best,'--','LineWidth',1.0);
    xlabel('Iteration'); ylabel('Best normalized objective');
    title('Independent-seed optimizer convergence: mean, standard deviation, best');
    legend('PSO +/- 1 SD','GWO +/- 1 SD','PSO mean','GWO mean','PSO best','GWO best','Location','best');
    exportgraphics(f,fullfile(outputDir,'Optimizer_Convergence_Statistics.png'),'Resolution',300);
    exportgraphics(f,fullfile(outputDir,'Optimizer_Convergence_Statistics.pdf'),'ContentType','vector'); close(f);
    files(end+1:end+2)={fullfile(outputDir,'Optimizer_Convergence_Statistics.png'), ...
        fullfile(outputDir,'Optimizer_Convergence_Statistics.pdf')};
end
end
