function fig = FOC_ProtectionDashboard(source,limits)
%FOC_PROTECTIONDASHBOARD Inspect recorded inverter protection scenarios.
% fig = FOC_ProtectionDashboard(cases,limits) accepts a struct array with
% Name and Trace (table) fields. Optional per-case Limits override limits.
% fig = FOC_ProtectionDashboard(matPath) reads dashboardCases or cases from
% the specified MAT file. Default: results_protection/Protection_Results.mat.
% The viewer uses stored bench data and does not run the simulation.

root = fileparts(fileparts(mfilename('fullpath')));
if nargin<1 || isempty(source)
    source=fullfile(root,'results_protection','Protection_Results.mat');
end
if nargin<2 || isempty(limits), limits=struct(); end
if ~isstruct(limits) || ~isscalar(limits)
    error('FOC:DashboardLimits','Limits must be a scalar structure.');
end

c = struct('background',[0.952 0.966 0.980],'navy',[0.090 0.169 0.267], ...
    'ink',[0.117 0.183 0.251],'muted',[0.304 0.379 0.462], ...
    'blue',[0.000 0.396 0.663],'teal',[0.000 0.484 0.408], ...
    'orange',[0.755 0.296 0.077],'purple',[0.475 0.287 0.614], ...
    'red',[0.679 0.153 0.200],'white',[1 1 1]);
desktop=get(groot,'ScreenSize');
width=min(1400,desktop(3)-44);
height=min(860,desktop(4)-94);
origin=desktop(1:2)+(desktop(3:4)-[width height])/2;
fig=uifigure('Name','Isaac Oguns | PMSM Inverter Protection', ...
    'Position',[origin width height],'Color',c.background,'Tag','FOCProtectionDashboard');
main=uigridlayout(fig,[5 1],'RowHeight',{64,40,53,'1x',108}, ...
    'Padding',[14 12 14 12],'RowSpacing',8,'BackgroundColor',c.background);

banner=uipanel(main,'BackgroundColor',c.navy,'BorderType','none');
banner.Layout.Row=1;
bannerGrid=uigridlayout(banner,[2 1],'RowHeight',{28,18}, ...
    'Padding',[14 6 14 5],'RowSpacing',1,'BackgroundColor',c.navy);
uilabel(bannerGrid,'Text','PMSM inverter protection','FontColor',c.white, ...
    'FontSize',21,'FontWeight','bold');
uilabel(bannerGrid,'Text','Isaac Oguns | Torque, DC link and fault response', ...
    'FontColor',[0.804 0.863 0.925],'FontSize',12);

toolbar=uigridlayout(main,[1 5],'ColumnWidth',{67,254,'1x',118,89}, ...
    'Padding',[0 3 0 3],'ColumnSpacing',8,'BackgroundColor',c.background);
toolbar.Layout.Row=2;
uilabel(toolbar,'Text','Scenario','FontColor',c.ink,'FontWeight','bold');
scenario=uidropdown(toolbar,'Items',{'No results loaded'},'ItemsData',0, ...
    'Value',0,'Enable','off','Tag','ScenarioSelector','ValueChangedFcn',@change_scenario);
sourceLabel=uilabel(toolbar,'Text','No results loaded','FontColor',c.muted, ...
    'Tag','ResultsSource','Tooltip','Source of the displayed trace');
uibutton(toolbar,'Text','Open results…','ButtonPushedFcn',@choose_source);
uibutton(toolbar,'Text','Reset time','ButtonPushedFcn',@reset_time);

cards=uigridlayout(main,[1 4],'ColumnWidth',{'1x','1x','1x','1x'}, ...
    'Padding',[0 0 0 0],'ColumnSpacing',8,'BackgroundColor',c.background);
cards.Layout.Row=3;
peakCurrent=metric_card(cards,'Measured phase peak',c.blue);
peakBus=metric_card(cards,'Maximum DC link',c.teal);
peakCharger=metric_card(cards,'Peak charger acceptance',c.purple);
faultState=metric_card(cards,'Latched fault',c.red);

if width>=1050, plotGridSize=[2 3]; else, plotGridSize=[3 2]; end
plotGrid=uigridlayout(main,plotGridSize,'RowHeight',repmat({'1x'},1,plotGridSize(1)), ...
    'ColumnWidth',repmat({'1x'},1,plotGridSize(2)),'Padding',[0 0 0 0], ...
    'RowSpacing',6,'ColumnSpacing',8,'BackgroundColor',c.background);
plotGrid.Layout.Row=4;
axTorque=make_axis(plotGrid,'TorquePlot');
axCurrent=make_axis(plotGrid,'CurrentPlot');
axBus=make_axis(plotGrid,'DCLinkPlot');
axPower=make_axis(plotGrid,'PowerPlot');
axMode=make_axis(plotGrid,'FaultModePlot');
axSync=make_axis(plotGrid,'SynchronizationPlot');
axesList=[axTorque axCurrent axBus axPower axMode axSync];

tableGrid=uigridlayout(main,[2 1],'RowHeight',{19,'1x'}, ...
    'Padding',[0 0 0 0],'RowSpacing',2,'BackgroundColor',c.background);
tableGrid.Layout.Row=5;
uilabel(tableGrid,'Text','Protection events','FontColor',c.ink,'FontWeight','bold');
events=uitable(tableGrid,'ColumnName',{'Time (s)','Event','Observation'}, ...
    'ColumnWidth',{75,174,'auto'},'ColumnEditable',[false false false], ...
    'Tag','ProtectionEvents','RowStriping','on');

cases=struct('Name',{},'Trace',{},'Limits',{});
fullTime=[];
if isstruct(source) || istable(source)
    set_cases(normalize_cases(source),'Supplied bench traces');
elseif isscalar(string(source)) && isfile(source)
    open_file(source);
else
    blank_plots();
    sourceLabel.Text='Open a recorded protection results MAT file.';
end

    function metric=metric_card(parent,label,color)
        panel=uipanel(parent,'BackgroundColor',c.white,'BorderType','none');
        layout=uigridlayout(panel,[2 1],'RowHeight',{16,'1x'}, ...
            'Padding',[10 5 10 4],'RowSpacing',0,'BackgroundColor',c.white);
        uilabel(layout,'Text',label,'FontSize',11,'FontColor',c.muted);
        metric=uilabel(layout,'Text','—','FontSize',16,'FontWeight','bold','FontColor',color);
    end

    function ax=make_axis(parent,tag)
        ax=uiaxes(parent,'FontSize',10,'BackgroundColor',c.white, ...
            'Tag',tag,'Box','on','XColor',c.muted,'YColor',c.muted);
        ax.Interactions=[dataTipInteraction zoomInteraction rulerPanInteraction];
    end

    function choose_source(~,~)
        [file,path]=uigetfile({'*.mat','MATLAB results (*.mat)'}, ...
            'Open inverter protection results',fullfile(root,'results_protection'));
        if isequal(file,0), return; end
        try
            open_file(fullfile(path,file));
        catch err
            uialert(fig,err.message,'Unable to load results');
        end
    end

    function open_file(path)
        arrays=whos('-file',char(path));
        names=string({arrays.name});
        preferred=["dashboardCases","cases","protectionCases","protectionResults","results"];
        match=find(ismember(preferred,names),1);
        if isempty(match)
            error('FOC:DashboardSchema','Expected dashboardCases or cases in %s.',char(path));
        end
        key=char(preferred(match));
        loaded=load(path,key);
        imported=normalize_cases(loaded.(key));
        [~,name,ext]=fileparts(char(path));
        set_cases(imported,[name ext]);
        sourceLabel.Tooltip=char(path);
    end

    function set_cases(newCases,description)
        if isempty(newCases)
            error('FOC:DashboardSchema','The source does not contain protection scenarios.');
        end
        for k=1:numel(newCases), validate_trace(newCases(k).Trace,newCases(k).Name); end
        cases=newCases;
        items=cellstr(string({cases.Name}));
        scenario.ItemsData=[];
        scenario.Items=items;
        scenario.ItemsData=1:numel(items);
        scenario.Value=1;
        scenario.Enable='on';
        sourceLabel.Text=description;
        sourceLabel.Tooltip=description;
        change_scenario();
    end

    function change_scenario(~,~)
        k=scenario.Value;
        if isempty(cases) || k<1 || k>numel(cases), return; end
        tr=cases(k).Trace;
        useLimits=overlay_limits(limits,cases(k).Limits);
        time=double(tr.Time_s(:));
        fullTime=[time(1),time(end)];
        if fullTime(1)==fullTime(2), fullTime=fullTime+[-0.001,0.001]; end
        for ax=axesList
            legend(ax,'off');
            cla(ax);
            ax.FontSize=10;
            ax.Box='on';
            ax.Interactions=[dataTipInteraction zoomInteraction rulerPanInteraction];
            xlabel(ax,'Time (s)');
            grid(ax,'on');
            hold(ax,'on');
        end

        line_signal(axTorque,time,tr,'TorqueCmd_Nm','Requested',c.muted,':');
        line_signal(axTorque,time,tr,'PermittedTorque_Nm','Permitted',c.teal,'--');
        line_signal(axTorque,time,tr,'MeanTorque_Nm','Measured mean',c.blue,'-');
        finish_axis(axTorque,'Command and achieved torque','Torque (N·m)');

        line_signal(axCurrent,time,tr,'CurrentPeakPhase_A','Measured phase peak',c.blue,'-');
        line_signal(axCurrent,time,tr,'RefCurrent_A','Reference d–q magnitude',c.teal,':');
        currentLimit=limit_series(tr,useLimits,{'ReferenceCurrentLimit_A','Imax','IrefMax_A'});
        phaseTrip=limit_series(tr,useLimits,{'PhaseCurrentTrip_A','IphaseTrip_A','HardOvercurrent_A'});
        limit_line(axCurrent,time,currentLimit,'D–q command ceiling',c.teal,'--');
        limit_line(axCurrent,time,phaseTrip,'Measured phase trip',c.red,'--');
        if isempty(currentLimit) && isempty(phaseTrip)
            finish_axis(axCurrent,'Measured current · limits unavailable','Current (A peak)');
        else
            finish_axis(axCurrent,'Phase current and separate limits','Current (A peak)');
        end

        line_signal(axBus,time,tr,'BusEnd_V','DC link',c.blue,'-');
        trip=limit_series(tr,useLimits,{'BusOvervoltageTrip_V','VdcTrip_V','VbusTrip_V'});
        on=limit_series(tr,useLimits,{'ChopperOn_V','VchopOn_V','VchopperOn_V'});
        off=limit_series(tr,useLimits,{'ChopperOff_V','VchopOff_V','VchopperOff_V'});
        limit_line(axBus,time,trip,'Bus trip',c.red,'--');
        limit_line(axBus,time,on,'Chopper on',c.orange,'--');
        limit_line(axBus,time,off,'Chopper off',c.orange,':');
        finish_axis(axBus,'DC link voltage','Voltage (V)');

        line_signal(axPower,time,tr,'ChargerCap_W','Charger cap',c.muted,'--',0.001);
        line_signal(axPower,time,tr,'ChargerAccepted_W','Accepted by charger',c.teal,'-',0.001);
        line_signal(axPower,time,tr,'Chopper_W','Dissipated in chopper',c.orange,'-',0.001);
        enabled=tr.ChargerEnabled~=0;
        event_markers(axPower,time,zeros(size(time)), ...
            [false; enabled(1:end-1) & ~enabled(2:end)],'Charger disabled',c.red,'v');
        finish_axis(axPower,'Charger and chopper power','Power (kW)');

        mode=double(tr.Mode(:));
        stairs(axMode,time,mode,'Color',c.blue,'LineWidth',1.45,'HandleVisibility','off');
        event_markers(axMode,time,mode,tr.TripEntered~=0,'Trip',c.red,'v');
        event_markers(axMode,time,mode,tr.ContactorOpened~=0,'Contactor open',c.orange,'o');
        event_markers(axMode,time,mode,tr.ResetAccepted~=0,'Reset accepted',c.teal,'d');
        axMode.YTick=0:4;
        axMode.YTickLabel={'Isolated','Conditioning','Running','Latched rundown','Latched isolated'};
        ylim(axMode,[-0.35 4.35]);
        finish_axis(axMode,'Protection state and events','');

        line_signal(axSync,time,tr,'BackEMF_V','Back EMF',c.blue,'-');
        line_signal(axSync,time,tr,'SyncLimit_V','Sync voltage allowance',c.purple,'--');
        rejected=tr.SyncRejected~=0;
        if any(rejected)
            rejectionStart=rejected & [true;~rejected(1:end-1)];
            event_markers(axSync,time,tr.BackEMF_V,rejectionStart,'Sync rejected',c.red,'v');
        end
        finish_axis(axSync,'Pre-enable synchronization','Voltage (V)');

        peakCurrent.Text=format_peak(tr.CurrentPeakPhase_A,'A',1);
        peakBus.Text=format_peak(tr.BusEnd_V,'V',1);
        peakCharger.Text=format_peak(0.001*tr.ChargerAccepted_W,'kW',2);
        codes=unique(double(tr.FaultCode(tr.FaultLatched~=0)),'stable');
        labels=arrayfun(@fault_name,codes,'UniformOutput',false);
        labels=labels(codes>0);
        if isempty(labels), faultState.Text='None recorded';
        else, faultState.Text=strjoin(labels,', '); end
        events.Data=event_rows(tr);
        reset_time();
        linkaxes(axesList,'x');
    end

    function blank_plots()
        titles={'Command and achieved torque','Phase current and separate limits', ...
            'DC link voltage','Charger and chopper power', ...
            'Protection state and events','Pre-enable synchronization'};
        for k=1:numel(axesList), title(axesList(k),titles{k}); end
        events.Data={[],'No data','Open a MAT file, or pass a scenario registry to the viewer.'};
    end

    function reset_time(~,~)
        if ~isempty(fullTime)
            for ax=axesList, xlim(ax,fullTime); end
        end
    end
end

function cases=normalize_cases(input)
% Convert the supported carriers to a single typed scenario registry.
if istable(input)
    input=struct('Name','Protection scenario','Trace',input);
end
if isstruct(input) && isscalar(input)
    nested={'dashboardCases','cases','protectionCases','Scenarios','scenarios'};
    for k=1:numel(nested)
        if isfield(input,nested{k}), cases=normalize_cases(input.(nested{k})); return; end
    end
end
if ~isstruct(input), error('FOC:DashboardSchema','Expected a scenario struct or trace table.'); end
names={'Name','name','Scenario','scenario'};
tables={'Trace','trace','Signals','signals','Data','data','Log','log'};
nameKey=first_field(input,names);
traceKey=first_field(input,tables);
if isempty(nameKey) || isempty(traceKey)
    if isscalar(input)
        keys=fieldnames(input);
        isTrace=cellfun(@(k)istable(input.(k)),keys);
        keys=keys(isTrace);
        cases=repmat(struct('Name','','Trace',table(),'Limits',struct()),numel(keys),1);
        for k=1:numel(keys), cases(k).Name=keys{k}; cases(k).Trace=input.(keys{k}); end
        if ~isempty(cases), return; end
    end
    error('FOC:DashboardSchema','Every scenario requires Name and Trace fields.');
end
limitKey=first_field(input,{'Limits','limits','P','parameters'});
cases=repmat(struct('Name','','Trace',table(),'Limits',struct()),numel(input),1);
for k=1:numel(input)
    cases(k).Name=char(string(input(k).(nameKey)));
    cases(k).Trace=input(k).(traceKey);
    if ~isempty(limitKey) && isstruct(input(k).(limitKey)) && isscalar(input(k).(limitKey))
        cases(k).Limits=input(k).(limitKey);
    end
end
end

function key=first_field(in,keys)
index=find(isfield(in,keys),1);
if isempty(index), key=''; else, key=keys{index}; end
end

function validate_trace(tr,name)
required={'Time_s','Mode','FaultCode','FaultLatched','TorqueCmd_Nm', ...
    'PermittedTorque_Nm','MeanTorque_Nm','BackEMF_V','SyncLimit_V','SyncRejected', ...
    'ContactorOpened','TripEntered','ResetAccepted','BusEnd_V','CurrentPeakPhase_A', ...
    'RefCurrent_A','ChargerCap_W','ChargerEnabled','ChargerAccepted_W','Chopper_W'};
if ~istable(tr) || isempty(tr)
    error('FOC:DashboardSchema','%s must contain a nonempty signal table.',name);
end
missing=setdiff(required,tr.Properties.VariableNames,'stable');
if ~isempty(missing)
    error('FOC:DashboardSchema','%s is missing %s.',name,strjoin(missing,', '));
end
for k=1:numel(required)
    y=tr.(required{k});
    if ~(isnumeric(y) || islogical(y)) || ~isreal(y) || ~iscolumn(y)
        error('FOC:DashboardSchema','%s.%s must be a real numeric column.',name,required{k});
    end
end
if any(~isfinite(tr.Time_s)) || any(diff(tr.Time_s)<=0)
    error('FOC:DashboardSchema','%s requires finite, strictly increasing Time_s.',name);
end
end

function merged=overlay_limits(base,patch)
merged=base;
keys=fieldnames(patch);
for k=1:numel(keys), merged.(keys{k})=patch.(keys{k}); end
end

function val=limit_series(tr,limits,candidates)
val=[];
for k=1:numel(candidates)
    key=candidates{k};
    if ismember(key,tr.Properties.VariableNames), item=tr.(key);
    elseif isfield(limits,key), item=limits.(key);
    else, continue;
    end
    if isnumeric(item) && isreal(item) && (isscalar(item) || numel(item)==height(tr)) && ...
            any(isfinite(item) & item>0,'all')
        val=double(item(:));
        return;
    end
end
end

function line_signal(ax,t,tr,key,caption,color,style,scale)
if nargin<8, scale=1; end
v=scale*double(tr.(key));
if any(isfinite(v)), plot(ax,t,v,'Color',color,'LineStyle',style, ...
    'LineWidth',1.4,'DisplayName',caption); end
end

function limit_line(ax,t,y,caption,color,style)
if isempty(y), return; end
if isscalar(y), y=repmat(y,numel(t),1); end
plot(ax,t,y,'Color',color,'LineStyle',style,'LineWidth',1.15,'DisplayName',caption);
end

function event_markers(ax,t,y,mask,label,color,marker)
if any(mask)
    plot(ax,t(mask),y(mask),marker,'MarkerSize',5,'Color',color, ...
        'MarkerFaceColor',color,'LineStyle','none','DisplayName',label);
end
end

function finish_axis(ax,name,unit)
title(ax,name,'FontSize',11,'FontWeight','bold');
ylabel(ax,unit);
hold(ax,'off');
children=ax.Children;
if ~isempty(children) && any(strcmp({children.HandleVisibility},'on'))
    lg=legend(ax,'show','Location','northwest','FontSize',8,'Box','off');
    lg.AutoUpdate='off';
end
end

function label=format_peak(y,unit,decimals)
ok=isfinite(y);
if any(ok), label=sprintf('%.*f %s',decimals,max(y(ok)),unit);
else, label='—'; end
end

function rows=event_rows(tr)
rows=cell(0,3);
for k=1:height(tr)
    time=sprintf('%.4f',tr.Time_s(k));
    if k>1 && tr.ChargerEnabled(k)~=tr.ChargerEnabled(k-1)
        if tr.ChargerEnabled(k), label='Charger enabled'; else, label='Charger disabled'; end
        rows(end+1,:)={time,label,sprintf('Cap %.2f kW',1e-3*tr.ChargerCap_W(k))}; %#ok<AGROW>
    end
    if tr.TripEntered(k)
        rows(end+1,:)={time,'Trip entered',fault_name(tr.FaultCode(k))}; %#ok<AGROW>
    end
    if tr.ContactorOpened(k)
        rows(end+1,:)={time,'Contactor opened','Motor isolated after the recorded rundown'}; %#ok<AGROW>
    end
    if tr.ResetAccepted(k)
        rows(end+1,:)={time,'Reset accepted','Fault latch reset by the supervisor'}; %#ok<AGROW>
    end
    if tr.SyncRejected(k) && (k==1 || ~tr.SyncRejected(k-1))
        rows(end+1,:)={time,'Synchronization rejected', ...
            sprintf('Back EMF %.1f V · allowance %.1f V',tr.BackEMF_V(k),tr.SyncLimit_V(k))}; %#ok<AGROW>
    end
end
if isempty(rows), rows={'—','No listed events','No charger, trip, isolation, reset, or sync transitions.'}; end
end

function name=fault_name(code)
switch double(code)
    case 0, name='No fault';
    case 1, name='Overcurrent';
    case 2, name='Overvoltage';
    otherwise, name=sprintf('Fault code %g',code);
end
end
