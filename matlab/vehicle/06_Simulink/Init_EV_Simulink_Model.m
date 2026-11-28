function Init_EV_Simulink_Model(model,replaceDefaults)
%INIT_EV_SIMULINK_MODEL Set default inputs when the SLX opens in a clean session.
% A caller can set strategyCode (1..6) or other inputs in the base workspace.
if nargin < 2, replaceDefaults = false; end
modelWorkspace = get_param(model,'ModelWorkspace');
defaults = getVariable(modelWorkspace,'evModelDefaults');
names = fieldnames(defaults);
for k = 1:numel(names)
    name = names{k};
    if replaceDefaults || ~evalin('base',sprintf('exist(''%s'',''var'')',name))
        assignin('base',name,defaults.(name));
    end
end
end
