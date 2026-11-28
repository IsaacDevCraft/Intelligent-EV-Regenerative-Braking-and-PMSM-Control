function T = FOC_ProtectedBench(profile,P,Q,variant)
%FOC_PROTECTEDBENCH Execute a zero-current isolated startup and test profile.
% Columns: time [s], torque command [N m], imposed shaft [rpm], positive
% charger acceptance cap [W], charger enable 0/1, momentary manual reset
% 0/1. Inputs are zero-order held; final row is only a terminal timestamp.
if nargin<2 || isempty(P), P = FOC_Parameters(); end
if nargin<3 || isempty(Q), Q = FOC_ProtectionParameters(P); end
if nargin<4, variant = 'averaged'; end
assert(isnumeric(profile) && isreal(profile) && size(profile,2)==6 && ...
    size(profile,1)>=2 && profile(1,1)==0 && all(diff(profile(:,1))>0), ...
    'FOCProtection:InvalidProfile','Use at least two increasing time rows and five input columns.');
times = profile(:,1);
steps = round(times(end)/P.Ts);
assert(steps>=1 && abs(steps*P.Ts-times(end))<1e-9,'FOCProtection:PartialInterval', ...
    'The test duration must be a whole number of PWM intervals.');
S = FOC_InitProtectedState(P,Q);
time = (0:steps-1)'*P.Ts;
segment = 1;
for k = 1:steps
    while segment<size(profile,1)-1 && time(k)>=times(segment+1)-P.Ts*1e-5
        segment = segment+1;
    end
    [S,row] = FOC_ProtectedStep(S,profile(segment,2:6),P,Q,variant);
    if k==1, rows = repmat(row,steps,1); end
    rows(k) = row;
end
T = addvars(struct2table(rows),time,'Before',1,'NewVariableNames','Time_s');
end
