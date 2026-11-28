function Isaac_Oguns_Model_Credit(model,project)
% Attach display credit without changing the model interface or solver.
name='Isaac Oguns';
set_param(model,'Creator',name,'ModifiedByFormat',name);
label=[name ' | ' project];
callback=['disp(''' label ''');'];
current=get_param(model,'StartFcn');
if ~contains(current,callback)
    if isempty(current)
        set_param(model,'StartFcn',callback);
    else
        set_param(model,'StartFcn',sprintf('%s\n%s',current,callback));
    end
end
handles=find_system(model,'FindAll','on','SearchDepth',1,'Type','annotation');
if any(arrayfun(@(h) strcmp(get_param(h,'Name'),label),handles)), return; end
credit=Simulink.Annotation(model,label);
credit.Position=[40 24];
credit.FontName='Arial';
credit.FontSize=16;
credit.FontWeight='bold';
end
