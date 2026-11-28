function [Snext,row] = FOC_ProtectedStep(S,u,P,Q,variant)
%FOC_PROTECTEDSTEP One controller-period update of a protected PMSM fixture.
% u = [requested electromagnetic torque Nm, externally imposed shaft rpm,
%      charger acceptance cap W, charger enable, rising-edge manual reset].
% Mode 0 isolated, 1 conditioning, 2 enabled, 3 latched/connected rundown,
% 4 latched/isolated. First fault code 1 phase overcurrent, 2 DC overvoltage.
% Inverter is ideal and connected or motor-side isolated. The three motor
% phases never open above the measured end-of-period clearance current.
if nargin<5, variant = 'averaged'; end
u = u(:);
assert(numel(u)==5 && isreal(u) && all(isfinite(u([1 2 4 5]))) && u(3)>=0 && ...
    (u(4)==0 || u(4)==1) && (u(5)==0 || u(5)==1), ...
    'FOCProtection:InvalidInput','Use five real inputs and a nonnegative charger cap.');
requested = u(1);
rpm = u(2);
chargeCap = u(3);
chargerEnabled = logical(u(4));
reset = logical(u(5));
resetEdge = reset && ~S.lastReset;
dt = P.Ts;
omega = rpm*(2*pi/60);
omega_e = P.p*omega;
theta = S.plant(3);
Estart = S.busEnergy_J;
Vstart = sqrt(2*Estart/Q.Cdc_F);
backEMF = abs(omega_e)*P.psi;
syncLimit = Q.SyncReserve*Vstart/sqrt(3);
speedGuard = abs(omega)<=P.omegaMax*(1+1e-12);
syncSafe = speedGuard && backEMF<=syncLimit && Vstart<Q.OvervoltageTrip_V;
Snext = S;
Snext.lastReset = reset;
opened = false;
closed = false;
resetAccepted = false;
syncRejected = false;
tripEntered = false;
mode = S.mode;

if S.faultCode==0 && Vstart>=Q.OvervoltageTrip_V
    Snext.faultCode = 2;
    tripEntered = true;
    if mode==1 || mode==2, mode = 3; else, mode = 4; end
end
if resetEdge && (mode==0 || mode==4) && syncSafe && abs(requested)<=1e-8 && ...
        Vstart<=Q.ResetMaxBus_V && hypot(S.plant(1),S.plant(2))<=Q.OpenCurrent_A
    mode = 0;
    Snext.faultCode = 0;
    Snext.syncInhibit = false;
    resetAccepted = true;
end
if mode==0 && ~syncSafe
    Snext.syncInhibit = true;
    syncRejected = true;
elseif mode==0 && Snext.syncInhibit
    syncRejected = true;
elseif mode==0
    % Reconnection does not change the winding currents. The PI starts
    % from the actual applied current, with its virtual hold voltage Ri.
    mode = 1;
    closed = true;
    Snext.previousRef = S.plant(1:2);
    Snext.integral = P.Rs*S.plant(1:2);
    Snext.meanBias = zeros(2,1);
    Snext.referenceKey = nan(3,1);
    Snext.conditionAge_s = 0;
end

connected = mode>=1 && mode<=3;
integralStart = Snext.integral;
permitted = 0;
chargePolicyLimited = false;
staticFeasible = true;
predictedFeasible = true;
voltageLimited = false;
currentLimited = false;
duty = [NaN;NaN;NaN];
vDQ = [0;0];
iRef = [0;0];
Te = 0;
idMean = 0;
iqMean = 0;
peakPhase = 0;
peakDQ = 0;
endPhase = 0;
Edc = 0;
Eac = 0;
Ecu = 0;
Eem = 0;
dWmag = 0;
Eisolation = 0;
if connected
    if mode==2 && speedGuard
        permitted = min(max(requested,-P.Tmax),P.Tmax);
        if permitted*omega<0
            % Upper bound on commanded generating mechanical power. The
            % actual charger sink is capped separately in the DC ledger.
            % Actual current can continue regenerating during rundown.
            effectiveCap = chargeCap;
            if ~chargerEnabled, effectiveCap = 0; end
            guarded = sign(permitted)*min(abs(permitted),effectiveCap/abs(omega));
            chargePolicyLimited = abs(guarded-permitted)>1e-8;
            permitted = guarded;
        end
    end
    key = [permitted;omega;Vstart];
    if ~isequal(key,Snext.referenceKey)
        [id,iq,target] = FOC_CurrentReference(permitted,omega,Vstart,P);
        Snext.referenceKey = key;
        Snext.targetRef = [id;iq];
        Snext.targetFeasible = target.referenceFeasible;
    end
    staticFeasible = Snext.targetFeasible;
    iRef = FOC_SlewReference(Snext.targetRef,Snext.previousRef,P);
    Snext.previousRef = iRef;
    [vDQ,duty,Snext.integral,control] = FOC_ControllerStep(S.plant(1:2),iRef, ...
        theta+0.5*omega_e*dt,omega,Vstart,Snext.integral,P,Snext.meanBias);
    [Snext.plant,M] = FOC_PlantStep(S.plant,duty,omega,Vstart,P,variant);
    Snext.meanBias = FOC_UpdateMeanCurrentBias(Snext.meanBias,S.plant(1:2), ...
        Snext.plant(1:2),[M.idMean;M.iqMean],P);
    Te = M.Te;
    idMean = M.idMean;
    iqMean = M.iqMean;
    peakPhase = max(abs([M.phaseIMin(:);M.phaseIMax(:)]));
    peakDQ = M.peakDqCurrent_A;
    endPhase = max(abs(M.phaseCurrentFinal_A));
    Edc = M.Edc;
    Eac = M.Eac;
    Ecu = M.Ecu;
    Eem = M.Eem;
    dWmag = M.dWmag;
    predictedFeasible = control.predictedCurrentFeasible;
    voltageLimited = control.voltageLimited;
    currentLimited = control.currentLimited;
    if mode==1
        if staticFeasible && norm([idMean;iqMean]-Snext.targetRef)<=Q.ConditionCurrentTol_A && ...
                abs(iRef(2))<=Q.ConditionCurrentTol_A
            Snext.conditionAge_s = Snext.conditionAge_s+dt;
            if Snext.conditionAge_s>=Q.ConditionMin_s-1e-12, mode = 2; end
        else
            Snext.conditionAge_s = 0;
        end
    end
else
    % Open motor contactor is an electrical isolation boundary. The
    % external shaft still turns and supplies the true electrical angle.
    Snext.plant(3) = mod(theta+omega_e*dt,2*pi);
end

floorEnergy = 0.5*Q.Cdc_F*Q.SourceFloor_V^2;
energy = Estart-Edc;
Echarger = 0;
if chargerEnabled
    Echarger = min(chargeCap*dt,max(0,energy-floorEnergy));
end
energy = energy-Echarger;
if ~Q.ChopperEnabled || Vstart<=Q.ChopperOff_V
    Snext.chopperOn = false;
elseif Vstart>=Q.ChopperOn_V
    Snext.chopperOn = true;
end
Echopper = 0;
if Snext.chopperOn
    Echopper = min([Q.ChopperMaxPower_W*dt,Vstart^2*dt/Q.ChopperResistance_Ohm, ...
        max(0,energy-floorEnergy)]);
end
energy = energy-Echopper;
Ebleed = Vstart^2/Q.BleedResistance_Ohm*dt;
energy = energy-Ebleed;
% Motor supply is an ideal one-way source that restores its voltage floor
% while drawing zero energy from a link raised by generation. Charger and
% chopper can never consume energy sourced by this clamp in the same step.
Esource = max(0,floorEnergy-energy);
Snext.busEnergy_J = energy+Esource;
Vend = sqrt(2*Snext.busEnergy_J/Q.Cdc_F);
phaseExceeded = peakPhase>=Q.PhaseTrip_A;
overvoltageExceeded = max(Vstart,Vend)>=Q.OvervoltageTrip_V;
if Snext.faultCode==0 && (phaseExceeded || overvoltageExceeded)
    if phaseExceeded, Snext.faultCode = 1; else, Snext.faultCode = 2; end
    if connected, mode = 3; else, mode = 4; end
    tripEntered = true;
end
if mode==3 && ~tripEntered && endPhase<=Q.OpenCurrent_A
    % Residual energy at near-zero measured current is dissipated in an
    % ideal opening clamp. Do not create a discontinuity without accounting
    % for its energy. Angle remains continuous.
    Eisolation = 0.75*(P.Ld*Snext.plant(1)^2+P.Lq*Snext.plant(2)^2);
    dWmag = dWmag-Eisolation;
    Snext.plant(1:2) = 0;
    Snext.integral = zeros(2,1);
    Snext.meanBias = zeros(2,1);
    Snext.previousRef = zeros(2,1);
    Snext.referenceKey = nan(3,1);
    Snext.conditionAge_s = 0;
    mode = 4;
    opened = true;
end
Snext.mode = mode;
dEcap = 0.5*Q.Cdc_F*(Vend^2-Vstart^2);
linkResidual = Esource-Edc-Echarger-Echopper-Ebleed-dEcap;
electricalResidual = Eac-Ecu-Eem-dWmag-Eisolation;
shaftDamping = P.B*omega^2*dt;
shaftWork = Eem-shaftDamping;
systemResidual = Esource-Echarger-Echopper-Ebleed-dEcap- ...
    Ecu-dWmag-Eisolation-shaftDamping-shaftWork;

row = struct('ModeStart',S.mode,'Mode',mode,'FaultCode',Snext.faultCode, ...
    'FaultLatched',Snext.faultCode>0,'TripEntered',tripEntered, ...
    'SyncRejected',syncRejected,'SyncInhibit',Snext.syncInhibit, ...
    'Connected',connected,'ConnectedEnd',mode>=1 && mode<=3, ...
    'ContactorClosed',closed,'ContactorOpened',opened,'ResetAccepted',resetAccepted, ...
    'TorqueCmd_Nm',requested,'PermittedTorque_Nm',permitted, ...
    'ReferenceTorque_Nm',1.5*P.p*(P.psi+(P.Ld-P.Lq)*iRef(1))*iRef(2), ...
    'MeanTorque_Nm',Te,'ShaftSpeed_rpm',rpm,'ElectricalAngleEnd_rad',Snext.plant(3), ...
    'BackEMF_V',backEMF,'SyncLimit_V',syncLimit,'SpeedLimitExceeded',~speedGuard, ...
    'BusStart_V',Vstart,'BusEnd_V',Vend,'PhaseTrip_A',Q.PhaseTrip_A, ...
    'OvervoltageTrip_V',Q.OvervoltageTrip_V,'OpenCurrent_A',Q.OpenCurrent_A, ...
    'CurrentPeakPhase_A',peakPhase,'CurrentPeakDQ_A',peakDQ,'CurrentPhaseAtEnd_A',endPhase, ...
    'PhaseTripExceeded',phaseExceeded,'OvervoltageExceeded',overvoltageExceeded, ...
    'RefCurrent_A',norm(iRef),'ReferenceCeiling_A',P.Imax, ...
    'IdReference_A',iRef(1),'IqReference_A',iRef(2), ...
    'IdStart_A',S.plant(1),'IqStart_A',S.plant(2), ...
    'IdMean_A',idMean,'IqMean_A',iqMean,'IdEnd_A',Snext.plant(1),'IqEnd_A',Snext.plant(2), ...
    'IdIntegralStart_V',integralStart(1),'IqIntegralStart_V',integralStart(2), ...
    'IdIntegralEnd_V',Snext.integral(1),'IqIntegralEnd_V',Snext.integral(2), ...
    'StaticReferenceFeasible',staticFeasible,'PredictedCurrentFeasible',predictedFeasible, ...
    'VoltageLimited',voltageLimited,'CurrentLimited',currentLimited, ...
    'InverterDC_W',Edc/dt,'AC_W',Eac/dt,'Electromagnetic_W',Eem/dt,'Copper_W',Ecu/dt, ...
    'ChargerCap_W',chargeCap,'ChargerEnabled',chargerEnabled,'ChargePolicyLimited',chargePolicyLimited, ...
    'ChargerAccepted_W',Echarger/dt,'ChopperEnabled',Q.ChopperEnabled, ...
    'ChopperOn',Snext.chopperOn,'Chopper_W',Echopper/dt,'Bleed_W',Ebleed/dt,'SourceFeed_W',Esource/dt, ...
    'EnergyCapChange_J',dEcap,'MagneticChange_J',dWmag,'IsolationDissipation_J',Eisolation, ...
    'ShaftWork_J',shaftWork,'DampingLoss_J',shaftDamping, ...
    'LinkBalanceResidual_J',linkResidual,'InverterBalanceResidual_J',Edc-Eac, ...
    'ElectricalBalanceResidual_J',electricalResidual,'SystemBalanceResidual_J',systemResidual, ...
    'VoltageCommand_V',hypot(vDQ(1),vDQ(2)),'DutyA',duty(1),'DutyB',duty(2),'DutyC',duty(3), ...
    'Interval',1);
end
