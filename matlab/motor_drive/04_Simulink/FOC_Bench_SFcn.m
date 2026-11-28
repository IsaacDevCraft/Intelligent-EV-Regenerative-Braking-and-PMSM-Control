function FOC_Bench_SFcn(block)
%FOC_BENCH_SFCN Native fixed-step PMSM dynamometer wrapper.
% The input is [torque command Nm; prescribed speed rad/s; stiff bus V].
% Update advances the discrete plant and PI states once every period.
% Outputs publishes the completed interval at its right endpoint.
setup(block);
end

function setup(block)
block.NumDialogPrms = 4;
block.DialogPrmsTunable = repmat({'Nontunable'},1,4);
P = block.DialogPrm(1).Data;
variantID = block.DialogPrm(2).Data;
assert(isscalar(variantID) && ismember(variantID,[1 2]), ...
    'PMSM_FOC_Bench:Variant','Select 1 (averaged) or 2 (switching).');
block.NumInputPorts = 1;
block.NumOutputPorts = 1;
block.SetPreCompPortInfoToDefaults;
block.InputPort(1).Dimensions = 3;
block.InputPort(1).DatatypeID = 0;
block.InputPort(1).Complexity = 'Real';
block.InputPort(1).DirectFeedthrough = false;
block.OutputPort(1).Dimensions = numel(FOC_BenchLogColumns());
block.OutputPort(1).DatatypeID = 0;
block.OutputPort(1).Complexity = 'Real';
block.SampleTimes = [P.Ts 0];
block.RegBlockMethod('PostPropagationSetup',@post_propagation);
block.RegBlockMethod('InitializeConditions',@initialize);
block.RegBlockMethod('Outputs',@outputs);
block.RegBlockMethod('Update',@update);
end

function post_propagation(block)
n = numel(FOC_BenchLogColumns());
names = {'PMSMCurrentAndAngle','PIVoltageIntegrator','ReferenceCacheKey', ...
    'CurrentReference','ReferenceTorque','CompletedInterval','CommandedCurrent','MeanCurrentBias'};
sizes = [3 2 3 2 1 n 2 2];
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
initialCurrent = block.DialogPrm(4).Data;
assert(numel(initialCurrent)==2 && isreal(initialCurrent) && ...
    all(isfinite(initialCurrent(:))), 'PMSM_FOC_Bench:InitialCurrent', ...
    'benchInitialCurrent must contain finite real d and q currents in amperes.');
block.Dwork(1).Data = [initialCurrent(:);0];
block.Dwork(2).Data = zeros(2,1);
block.Dwork(3).Data = nan(3,1);
block.Dwork(4).Data = zeros(2,1);
block.Dwork(5).Data = 0;
initial = zeros(numel(FOC_BenchLogColumns()),1);
initial(11:12) = initialCurrent(:);
initial(28) = Inf;
initial(34) = 0;
block.Dwork(6).Data = initial;
block.Dwork(7).Data = initialCurrent(:);
block.Dwork(8).Data = zeros(2,1);
end

function outputs(block)
block.OutputPort(1).Data = block.Dwork(6).Data;
end

function update(block)
P = block.DialogPrm(1).Data;
t = block.CurrentTime;
stopTime = block.DialogPrm(3).Data;
if t>=stopTime-P.Ts*1e-5, return; end
data = block.InputPort(1).Data(:);
requested = data(1);
omega = data(2);
Vdc = data(3);
state = block.Dwork(1).Data;
integral = block.Dwork(2).Data;
if ~isequal(data,block.Dwork(3).Data)
    [id,iq] = FOC_CurrentReference(requested,omega,Vdc,P);
    iRef = [id;iq];
    referenceTorque = 1.5*P.p*(P.psi+(P.Ld-P.Lq)*id)*iq;
    block.Dwork(3).Data = data;
    block.Dwork(4).Data = iRef;
    block.Dwork(5).Data = referenceTorque;
else
    iRef = block.Dwork(4).Data;
    referenceTorque = block.Dwork(5).Data;
end
if block.DialogPrm(2).Data==1
    variant = 'averaged';
else
    variant = 'switching';
end
thetaMid = state(3)+0.5*P.p*omega*P.Ts;
commandedCurrent = FOC_SlewReference(iRef,block.Dwork(7).Data,P);
meanBias = block.Dwork(8).Data;
[vDQ,duty,nextIntegral] = FOC_ControllerStep(state(1:2),commandedCurrent, ...
    thetaMid,omega,Vdc,integral,P,meanBias);
[next,S] = FOC_PlantStep(state,duty,omega,Vdc,P,variant);
Edamping = P.B*omega^2*P.Ts;
Eshaft = S.Eem-Edamping;
mechanicalResidual = S.Eem-Eshaft-Edamping;
peak = max([norm([S.idEnd S.iqEnd]);abs(S.phaseIMin(:));abs(S.phaseIMax(:))]);
if isfield(S,'peakDQCurrent'), peak=max(peak,S.peakDQCurrent); end
phaseARange = S.phaseIMax(1)-S.phaseIMin(1);
row = [t omega requested requested referenceTorque S.Te iRef(:).' ...
    S.idMean S.iqMean S.idEnd S.iqEnd S.Edc/P.Ts S.Eac/P.Ts ...
    S.Ecu/P.Ts S.Eem/P.Ts S.dWmag S.residual S.Edc-S.Eac ...
    0 Eshaft Edamping mechanicalResidual norm(vDQ) norm(iRef) peak ...
    phaseARange Inf duty(:).' state(3) Vdc 1];
block.Dwork(1).Data = next;
block.Dwork(2).Data = nextIntegral;
block.Dwork(6).Data = row(:);
block.Dwork(7).Data = commandedCurrent;
block.Dwork(8).Data = FOC_UpdateMeanCurrentBias(meanBias,state(1:2),next(1:2), ...
    [S.idMean;S.iqMean],P);
end
