function [trace,simout] = FOC_RunProtectedNative(profile,P,Q,variant,modelPath)
%FOC_RUNPROTECTEDNATIVE Execute the native protection bench and read its log.
% The first logged sample is an initial placeholder and is excluded.
% trace.Time_s is each interval start. simout.Time is the right endpoint.
if nargin<4 || isempty(variant), variant = 'switching'; end
if nargin<5 || isempty(modelPath)
    folder = fileparts(mfilename('fullpath'));
    modelPath = fullfile(folder,'PMSM_FOC_Protection_Bench.slx');
    if ~isfile(modelPath), modelPath = FOC_BuildProtectedBenchModel(folder,P,Q); end
end
model = 'PMSM_FOC_Protection_Bench';
load_system(modelPath);
variant = validatestring(variant,{'averaged','switching'});
mw = get_param(model,'ModelWorkspace');
columns = getVariable(mw,'protectedLogColumns');
si = Simulink.SimulationInput(model);
si = si.setVariable('protectedProfile',profile,'Workspace',model);
si = si.setVariable('benchP',P,'Workspace',model);
si = si.setVariable('benchQ',Q,'Workspace',model);
si = si.setVariable('variantID',1+strcmp(variant,'switching'),'Workspace',model);
result = sim(si);
simout = result.get('simout');
data = simout.Data;
if size(data,1)~=numel(simout.Time)
    data = reshape(permute(data,[3 1 2]),numel(simout.Time),[]);
end
assert(size(data,2)==numel(columns),'FOC_RunProtectedNative:LogShape', ...
    'Unexpected Simulink protection log width.');
interval = data(:,strcmp(columns,'Interval')) == 1;
trace = array2table(data(interval,:),'VariableNames',columns);
end
