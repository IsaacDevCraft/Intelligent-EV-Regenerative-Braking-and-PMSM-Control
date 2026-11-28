function EV_Dashboard()
%EV_DASHBOARD Interactive strategy, cycle, and result viewer.
root=fileparts(fileparts(mfilename('fullpath'))); addpath(genpath(root));
desktop=get(groot,'ScreenSize');
windowSize=[min(1420,desktop(3)-48) min(900,desktop(4)-90)];
origin=desktop(1:2)+(desktop(3:4)-windowSize)/2;
fig=uifigure('Name','Isaac Oguns | EV Regenerative Braking Workbench', ...
    'Position',[origin windowSize],'Color',[0.97 0.98 0.99]);
layout=uigridlayout(fig,[4 1]);
layout.RowHeight={94,'1x',190,26}; layout.Padding=[16 16 16 12]; layout.RowSpacing=10;

controls=uipanel(layout,'Title','Isaac Oguns | Simulation setup','FontWeight','bold');
controls.Layout.Row=1;
ctl=uigridlayout(controls,[2 6]);
ctl.RowHeight={28,28}; ctl.ColumnWidth={130,190,110,'1x',140,180};
uilabel(ctl,'Text','Driving cycle','FontWeight','bold');
cycleDrop=uidropdown(ctl,'Items',{'Illustrative demo','UDDS','FTP-75 full','NEDC','WLTC Class 3b','HWFET','Custom CSV'}, ...
    'Value','UDDS','ValueChangedFcn',@cycleChanged);
cycleDrop.Layout.Column=2; cycleDrop.Layout.Row=1;
modeLabel=uilabel(ctl,'Text','Run mode','FontWeight','bold');
modeLabel.Layout.Row=1; modeLabel.Layout.Column=3;
modeDrop=uidropdown(ctl,'Items',{'validated','quick','noopt'},'Value','validated');
modeDrop.Layout.Row=1; modeDrop.Layout.Column=4;
runButton=uibutton(ctl,'Text','Run strategy comparison','FontWeight','bold', ...
    'ButtonPushedFcn',@runComparison);
runButton.Layout.Row=1; runButton.Layout.Column=[5 6];
pathLabel=uilabel(ctl,'Text','Custom CSV path');
pathLabel.Layout.Row=2; pathLabel.Layout.Column=1;
pathField=uieditfield(ctl,'text','Value','');
pathField.Layout.Row=2; pathField.Layout.Column=[2 4]; pathField.Enable='off';
modeHelp=uilabel(ctl,'Text','Six strategies in validated and quick modes', ...
    'FontColor',[0.28 0.34 0.42]);
modeHelp.Layout.Row=2; modeHelp.Layout.Column=[5 6];

tabs=uitabgroup(layout); tabs.Layout.Row=2;
speedTab=uitab(tabs,'Title','Speed tracking');
socTab=uitab(tabs,'Title','Battery SOC');
brakeTab=uitab(tabs,'Title','Brake torque');
energyTab=uitab(tabs,'Title','Energy comparison');
axSpeed=uiaxes(uigridlayout(speedTab,[1 1]));
axSoc=uiaxes(uigridlayout(socTab,[1 1]));
axBrake=uiaxes(uigridlayout(brakeTab,[1 1]));
axEnergy=uiaxes(uigridlayout(energyTab,[1 1]));
title(axSpeed,'Reference and actual speed'); xlabel(axSpeed,'Time (s)'); ylabel(axSpeed,'Speed (km/h)'); grid(axSpeed,'on');
title(axSoc,'Battery state of charge'); xlabel(axSoc,'Time (s)'); ylabel(axSoc,'SOC (%)'); grid(axSoc,'on');
title(axBrake,'Regenerative and friction brake torque'); xlabel(axBrake,'Time (s)'); ylabel(axBrake,'Wheel torque (Nm)'); grid(axBrake,'on');
title(axEnergy,'Energy by strategy'); ylabel(axEnergy,'Energy'); grid(axEnergy,'on');

resultTable=uitable(layout,'ColumnSortable',true,'RowStriping','on');
resultTable.Layout.Row=3;
status=uilabel(layout,'Text','Ready','FontColor',[0.18 0.37 0.27]); status.Layout.Row=4;

    function cycleChanged(~,~)
        pathField.Enable=ternary(strcmp(cycleDrop.Value,'Custom CSV'),'on','off');
    end

    function runComparison(~,~)
        runButton.Enable='off'; status.Text='Running vehicle simulation'; status.FontColor=[0.55 0.35 0.05]; drawnow;
        try
            switch cycleDrop.Value
                case 'Illustrative demo', cycleFile=[];
                case 'UDDS', cycleFile=fullfile(root,'02_Driving_Cycles','UDDS.csv');
                case 'FTP-75 full', cycleFile=fullfile(root,'02_Driving_Cycles','FTP75.csv');
                case 'NEDC', cycleFile=fullfile(root,'02_Driving_Cycles','NEDC.csv');
                case 'WLTC Class 3b', cycleFile=fullfile(root,'02_Driving_Cycles','WLTC_Class3b.csv');
                case 'HWFET', cycleFile=fullfile(root,'02_Driving_Cycles','HWFET.csv');
                case 'Custom CSV'
                    cycleFile=strtrim(pathField.Value);
                    if isempty(cycleFile), error('Enter a CSV path or select a bundled cycle.'); end
                otherwise, error('Unsupported cycle selection.');
            end
            data=run_project(cycleFile,modeDrop.Value,false);
            draw_comparison(data);
            metrics=struct2table(vertcat(data.Metrics));
            metrics=addvars(metrics,string({data.Name})','Before',1,'NewVariableNames','Strategy');
            resultTable.Data=metrics;
            status.Text=sprintf('Completed %d strategies on %s.',numel(data),cycleDrop.Value);
            status.FontColor=[0.18 0.37 0.27];
        catch exception
            status.Text='Run failed; see the MATLAB error dialog.';
            status.FontColor=[0.72 0.16 0.16];
            uialert(fig,exception.message,'Simulation did not complete','Icon','error');
        end
        runButton.Enable='on';
    end

    function draw_comparison(data)
        colors=lines(numel(data)); cla(axSpeed); cla(axSoc); cla(axBrake);
        cla(axEnergy,'reset'); hold(axSpeed,'on'); hold(axSoc,'on'); hold(axBrake,'on');
        tr0=data(1).Trace;
        plot(axSpeed,tr0.time_s,tr0.referenceSpeed_mps*3.6,'k--','LineWidth',1.3);
        legends=["Reference",string({data.Name})];
        brakeLegend=strings(1,2*numel(data));
        for k=1:numel(data)
            tr=data(k).Trace;
            plot(axSpeed,tr.time_s,tr.speed_mps*3.6,'Color',colors(k,:),'LineWidth',1.0);
            plot(axSoc,tr.time_s,100*tr.SOC,'Color',colors(k,:),'LineWidth',1.0);
            plot(axBrake,tr.time_s,tr.regenerativeWheelTorque_Nm, ...
                'Color',colors(k,:),'LineWidth',1.0);
            plot(axBrake,tr.time_s,tr.frontFrictionTorque_Nm+tr.rearFrictionTorque_Nm, ...
                '--','Color',colors(k,:),'LineWidth',0.9);
            brakeLegend(2*k-1)=string(data(k).Name)+" regen";
            brakeLegend(2*k)=string(data(k).Name)+" friction";
        end
        hold(axSpeed,'off'); hold(axSoc,'off'); hold(axBrake,'off');
        legend(axSpeed,legends,'Location','best'); legend(axSoc,string({data.Name}),'Location','best');
        legend(axBrake,brakeLegend,'Location','eastoutside');
        names=string({data.Name});
        recovery=arrayfun(@(x)x.Metrics.RecoveredEnergy_kWh,data)';
        netUse=arrayfun(@(x)x.Metrics.EnergyConsumption_WhPerKm,data)';
        hold(axEnergy,'on');
        yyaxis(axEnergy,'left'); bar(axEnergy,1:numel(data),recovery,0.38,'FaceColor',[0.12 0.56 0.39]);
        ylabel(axEnergy,'Recovered energy (kWh)');
        yyaxis(axEnergy,'right'); plot(axEnergy,1:numel(data),netUse,'o-','Color',[0.78 0.33 0.14],'LineWidth',1.4);
        ylabel(axEnergy,'Net battery use (Wh/km)');
        axEnergy.XTick=1:numel(data); axEnergy.XTickLabel=names; axEnergy.XTickLabelRotation=25;
        grid(axEnergy,'on'); legend(axEnergy,{'Recovered energy','Net battery use'},'Location','best');
    end

    function value=ternary(condition,a,b)
        if condition, value=a; else, value=b; end
    end
end
