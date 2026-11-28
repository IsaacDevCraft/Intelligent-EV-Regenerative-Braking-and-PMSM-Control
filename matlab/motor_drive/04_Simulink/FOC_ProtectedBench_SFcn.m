function FOC_ProtectedBench_SFcn(block)
%FOC_PROTECTEDBENCH_SFCN Period-by-period native protection harness.
% The discrete numerical state is owned by the block instance. Update calls
% FOC_ProtectedStep once. Outputs only publishes the completed interval.
setup(block);
end

function setup(block)
block.NumDialogPrms = 5;
block.DialogPrmsTunable = repmat({'Nontunable'},1,5);
P = block.DialogPrm(1).Data;
variantID = block.DialogPrm(3).Data;
assert(isscalar(variantID) && ismember(variantID,[1 2]), ...
    'FOC_ProtectedBench_SFcn:Variant','Select 1 (averaged) or 2 (switching).');
names = block.DialogPrm(5).Data;
block.NumInputPorts = 1;
block.NumOutputPorts = 1;
block.SetPreCompPortInfoToDefaults;
block.InputPort(1).Dimensions = 5;
block.InputPort(1).DatatypeID = 0;
block.InputPort(1).Complexity = 'Real';
block.InputPort(1).DirectFeedthrough = false;
block.OutputPort(1).Dimensions = numel(names);
block.OutputPort(1).DatatypeID = 0;
block.OutputPort(1).Complexity = 'Real';
block.SampleTimes = [P.Ts 0];
block.RegBlockMethod('PostPropagationSetup',@post_propagation);
block.RegBlockMethod('InitializeConditions',@initialize);
block.RegBlockMethod('Outputs',@outputs);
block.RegBlockMethod('Update',@update);
end

function post_propagation(block)
P = block.DialogPrm(1).Data;
Q = block.DialogPrm(2).Data;
packed = FOC_PackProtectedState(FOC_InitProtectedState(P,Q));
columns = block.DialogPrm(5).Data;
names = {'ProtectedMachineAndLinkState','CompletedInterval'};
sizes = [numel(packed),numel(columns)];
block.NumDworks = numel(names);
for k = 1:numel(names)
    block.Dwork(k).Name = names{k};
    block.Dwork(k).Dimensions = sizes(k);
    block.Dwork(k).DatatypeID = 0;
    block.Dwork(k).Complexity = 'Real';
    block.Dwork(k).UsedAsDiscState = true;
end
end

function initialize(block)
P = block.DialogPrm(1).Data;
Q = block.DialogPrm(2).Data;
packed = FOC_PackProtectedState(FOC_InitProtectedState(P,Q));
block.Dwork(1).Data = packed(:);
columns = block.DialogPrm(5).Data;
initial = zeros(numel(columns),1);
initial(strcmp(columns,'BusStart_V') | strcmp(columns,'BusEnd_V')) = Q.InitialBus_V;
block.Dwork(2).Data = initial;
end

function outputs(block)
block.OutputPort(1).Data = block.Dwork(2).Data;
end

function update(block)
P = block.DialogPrm(1).Data;
Q = block.DialogPrm(2).Data;
t = block.CurrentTime;
stopTime = block.DialogPrm(4).Data;
if t>=stopTime-P.Ts*1e-5, return; end
if block.DialogPrm(3).Data==1
    variant = 'averaged';
else
    variant = 'switching';
end
S = FOC_UnpackProtectedState(block.Dwork(1).Data);
u = block.InputPort(1).Data;
[next,row] = FOC_ProtectedStep(S,u(:).',P,Q,variant);
columns = block.DialogPrm(5).Data;
values = zeros(numel(columns),1);
values(1) = t;
for k = 2:numel(columns)
    values(k) = double(row.(columns{k}));
end
packed = FOC_PackProtectedState(next);
block.Dwork(1).Data = packed(:);
block.Dwork(2).Data = values;
end
