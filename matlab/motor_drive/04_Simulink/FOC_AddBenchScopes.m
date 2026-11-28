function paths = FOC_AddBenchScopes(model,sourcePort,names,groups)
%FOC_ADDBENCHSCOPES Attach labelled native Scope blocks to bench log channels.
% groups columns: scope name, y-axis units, fields in names, line labels.
% A field starting with '=' is a model-workspace Constant expression.
paths = cell(size(groups,1),1);
for group = 1:size(groups,1)
    heading = groups{group,1};
    units = groups{group,2};
    fields = groups{group,3};
    labels = groups{group,4};
    [known,index] = ismember(fields,names);
    constant = startsWith(fields,'=');
    known = known | constant;
    assert(all(known),'FOC_AddBenchScopes:UnknownSignal', ...
        'Scope %s requests missing log fields: %s.',heading,strjoin(fields(~known),', '));
    positionY = 215+(group-1)*88;
    viewName = sprintf('Scope Channels %02d',group);
    view = [model '/' viewName];
    scopeName = ['Scope - ' heading];
    scope = [model '/' scopeName];
    add_block('built-in/Subsystem',view,'Position',[650 positionY 790 positionY+62]);
    children = find_system(view,'SearchDepth',1,'Type','Block');
    for j = 2:numel(children), delete_block(children{j}); end
    set_param(view,'Description',['Signals for the ' heading ' Scope.']);
    add_block('built-in/Inport',[view '/Interval Vector'], ...
        'Position',[30 32 63 54]);
    for j = 1:numel(fields)
        rowY = 25+(j-1)*51;
        blockName = sprintf('Channel %d',j);
        outputName = fields{j};
        if constant(j)
            outputName = sprintf('Threshold %d',j);
            expression = fields{j}(2:end);
            add_block('simulink/Sources/Constant',[view '/' blockName], ...
                'Value',expression,'SampleTime','benchP.Ts', ...
                'Position',[120 rowY 172 rowY+30]);
        else
            add_block('simulink/Signal Routing/Selector',[view '/' blockName], ...
                'NumberOfDimensions','1','IndexMode','One-based', ...
                'InputPortWidth',num2str(numel(names)), ...
                'IndexOptionArray',{'Index vector (dialog)'}, ...
                'IndexParamArray',{num2str(index(j))}, ...
                'Position',[120 rowY 172 rowY+30]);
            add_line(view,'Interval Vector/1',[blockName '/1'],'autorouting','on');
        end
        add_block('built-in/Outport',[view '/' outputName], ...
            'Port',num2str(j),'Position',[234 rowY+5 266 rowY+25]);
        add_line(view,[blockName '/1'],[outputName '/1'],'autorouting','on');
    end
    add_block('simulink/Sinks/Scope',scope,'Position',[925 positionY 1085 positionY+62]);
    cfg = get_param(scope,'ScopeConfiguration');
    cfg.NumInputPorts = num2str(numel(fields));
    cfg.FrameBasedProcessing = false;
    cfg.LayoutDimensions = [1 1];
    cfg.OpenAtSimulationStart = false;
    cfg.ShowLegend = true;
    cfg.ShowGrid = true;
    cfg.TimeUnits = 'Seconds';
    cfg.AxesScaling = 'Auto';
    cfg.Title = heading;
    cfg.YLabel = units;
    cfg.DataLogging = false;
    add_line(model,sourcePort,[viewName '/1'],'autorouting','on');
    for j = 1:numel(fields)
        line = add_line(model,sprintf('%s/%d',viewName,j), ...
            sprintf('%s/%d',scopeName,j),'autorouting','on');
        set_param(line,'Name',labels{j});
    end
    paths{group} = scope;
end
end
