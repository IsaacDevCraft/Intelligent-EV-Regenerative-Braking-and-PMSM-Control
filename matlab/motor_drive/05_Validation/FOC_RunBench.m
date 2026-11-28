function trace=FOC_RunBench(profile,P,variant,initialCurrent)
%FOC_RUNBENCH Run an electrical dynamometer fixture with optional free rotor.
% profile columns are time s, electromagnetic torque command Nm, shaft rpm,
% optional terminal charge cap W (stiff-source policy test), optional shaft
% load Nm. Last row is the terminal timestamp. Input vectors hold by row.
% To run the inertial rotor, set the load column finite; first rpm is initial.
if nargin<4, initialCurrent=[0;0]; end
time=profile(:,1);
assert(size(profile,2)>=3 && numel(time)>=2 && time(1)==0 && all(diff(time)>0));
steps=round(time(end)/P.Ts);
assert(abs(steps*P.Ts-time(end))<1e-9,'Bench duration must span whole control periods.');
cycleTime=(0:steps)'*P.Ts;
columns={'Time_s','Omega_rad_s','Command_Nm','Permitted_Nm','Reference_Nm', ...
    'MeanTorque_Nm','IdReference_A','IqReference_A','IdMean_A','IqMean_A', ...
    'IdEnd_A','IqEnd_A','DC_W','AC_W','Copper_W','Electromagnetic_W', ...
    'MagneticChange_J','ElectricalResidual_J','DCPortResidual_J', ...
    'KineticChange_J','ShaftWork_J','DampingLoss_J','MechanicalResidual_J', ...
    'VoltageCommand_V','CurrentReference_A','CurrentPeak_A','PhaseARange_A', ...
    'ChargeLimit_W','DutyA','DutyB','DutyC','RotorAngle_rad','Bus_V','Interval'};
data=zeros(steps+1,numel(columns));
state=[initialCurrent(:);0];
omega=profile(1,3)*2*pi/60;
integral=zeros(2,1);
commandedCurrent=state(1:2);
meanBias=zeros(2,1);
referenceKey=[NaN NaN NaN];
iRef=zeros(2,1);
referenceTorque=NaN;
segment=1;
for k=1:steps
    t=cycleTime(k);
    while segment<size(profile,1)-1 && t>=profile(segment+1,1)-P.Ts*1e-5
        segment=segment+1;
    end
    requested=profile(segment,2);
    if size(profile,2)>=4, chargeCap=profile(segment,4); else, chargeCap=Inf; end
    freeRotor=size(profile,2)>=5 && isfinite(profile(segment,5));
    if freeRotor
        shaftLoad=profile(segment,5);
    else
        omega=profile(segment,3)*2*pi/60;
        shaftLoad=NaN;
    end
    previousOmega=omega;
    permitted=apply_charge_guard(requested,omega,chargeCap);
    key=[permitted omega P.Vdc];
    if ~isequal(key,referenceKey)
        [id,iq]=FOC_CurrentReference(permitted,omega,P.Vdc,P);
        iRef=[id;iq];
        referenceTorque=1.5*P.p*(P.psi+(P.Ld-P.Lq)*id)*iq;
        referenceKey=key;
    end
    commandedCurrent=FOC_SlewReference(iRef,commandedCurrent,P);
    [vDQ,duty,integral]=FOC_ControllerStep(state(1:2),commandedCurrent, ...
        state(3)+0.5*P.p*omega*P.Ts,omega,P.Vdc,integral,P,meanBias);
    if freeRotor
        wMid=omega;
        % Implicit midpoint couples the same electromagnetic work to the
        % rotor. Iterate the torque/speed solution with duty held per period.
        for iter=1:12
            [next,S]=FOC_PlantStep(state,duty,wMid,P.Vdc,P,variant);
            candidate=(omega+P.Ts*(S.Te-shaftLoad-P.B*omega/2)/P.J)/ ...
                (1+P.Ts*P.B/(2*P.J));
            targetMid=0.5*(omega+candidate);
            if abs(targetMid-wMid)<1e-10, break; end
            wMid=targetMid;
        end
        assert(abs(S.Eem-(S.Te*targetMid*P.Ts))<1e-8, ...
            'FOC_RunBench:RotorCoupling','Rotor midpoint iteration did not converge.');
        nextOmega=candidate;
        dK=0.5*P.J*(nextOmega^2-omega^2);
        Eshaft=shaftLoad*wMid*P.Ts;
    else
        wMid=omega;
        nextOmega=omega;
        [next,S]=FOC_PlantStep(state,duty,wMid,P.Vdc,P,variant);
        dK=0;
        Eshaft=S.Eem-P.B*wMid^2*P.Ts; % Reaction work at imposed speed.
    end
    Edamping=P.B*wMid^2*P.Ts;
    EmechResidual=S.Eem-Eshaft-Edamping-dK;
    peakCurrent=norm([S.idEnd S.iqEnd]);
    phaseARange=NaN;
    if isfield(S,'phaseIMin') && isfield(S,'phaseIMax')
        phaseARange=S.phaseIMax(1)-S.phaseIMin(1);
        peakCurrent=max([peakCurrent;abs(S.phaseIMin(:));abs(S.phaseIMax(:))]);
    end
    if isfield(S,'peakDQCurrent'), peakCurrent=max(peakCurrent,S.peakDQCurrent); end
    data(k,:)=[t previousOmega requested permitted referenceTorque S.Te iRef(:)' ...
        S.idMean S.iqMean S.idEnd S.iqEnd S.Edc/P.Ts S.Eac/P.Ts ...
        S.Ecu/P.Ts S.Eem/P.Ts S.dWmag S.residual S.Edc-S.Eac ...
        dK Eshaft Edamping EmechResidual norm(vDQ) norm(iRef) peakCurrent ...
        phaseARange chargeCap duty(:)' state(3) P.Vdc 1];
    meanBias=FOC_UpdateMeanCurrentBias(meanBias,state(1:2),next(1:2), ...
        [S.idMean;S.iqMean],P);
    state=next;
    omega=nextOmega;
end
data(end,:)=data(end-1,:);
data(end,[1 2 11 12 32 34])=[time(end) omega state(1:2)' state(3) 0];
trace=array2table(data,'VariableNames',columns);
end

function cmd=apply_charge_guard(cmd,w,cap)
if cmd*w<0 && isfinite(cap)
    cmd=sign(cmd)*min(abs(cmd),max(0,cap)/max(abs(w),eps));
end
end
