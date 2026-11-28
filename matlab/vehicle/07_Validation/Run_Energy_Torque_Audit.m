function T = Run_Energy_Torque_Audit(traces, strategies, P, outputFile)
%RUN_ENERGY_TORQUE_AUDIT Independently reconstruct plant work and wheel torque.
% Model rates are held constant by EV_Step over each numerical interval.
% Mechanical work uses the actual displacement of that interval.
rows = cell(numel(traces),11);
for k = 1:numel(traces)
    tr = traces{k};
    t = tr.time_s;
    h = diff(t);
    i = 1:numel(h);
    v = tr.speed_mps(i);
    vNext = tr.speed_mps(i+1);
    ds = diff(tr.distance_m);
    Froll = P.vehicle.m*P.vehicle.g*P.vehicle.Crr*cos(P.vehicle.gradeRad);
    Fgrade = P.vehicle.m*P.vehicle.g*sin(P.vehicle.gradeRad);
    Faero = 0.5*P.vehicle.rho*P.vehicle.Cd*P.vehicle.Af*v.^2;
    Fnet = tr.tractionForce_N(i)-tr.brakeActual_N(i)-(Froll+Fgrade+Faero);
    mEff = P.vehicle.delta*P.vehicle.m;
    kineticChange = 0.5*mEff*(vNext.^2-v.^2);
    work = Fnet.*ds;
    residual = kineticChange-work;
    % The last interval can be clamped to zero speed. Report its separate
    % absolute work residual rather than counting it as an ordinary step.
    terminal = v > 0 & vNext == 0;
    ordinary = (v > 0 | vNext > 0) & ~terminal;
    wheelBrakeTorque = tr.brakeActual_N(i)*P.vehicle.rw;
    componentTorque = tr.regenerativeWheelTorque_Nm(i)+ ...
        tr.frontFrictionTorque_Nm(i)+tr.rearFrictionTorque_Nm(i);
    regen = tr.regenForce_N(i) > 0 | tr.brakeActual_N(i) > 0;
    regenShaftTorque = tr.regenForce_N(i)*P.vehicle.rw*P.vehicle.etaGear/P.vehicle.ig;
    traction = tr.tractionForce_N(i) > 0;
    tractionShaftTorque = tr.tractionForce_N(i)*P.vehicle.rw/ ...
        (P.vehicle.ig*P.vehicle.etaGear);
    I = tr.batteryCurrent_A(i);
    currentRate = P.battery.etaCharge*max(I,0)-max(-I,0)/P.battery.etaDischarge;
    socPredicted = sum(currentRate.*h)/(3600*P.battery.QAh);
    socError = tr.SOC(end)-tr.SOC(1)-socPredicted;
    dcError = tr.batteryPower_W(i)-P.battery.V*I;
    omega = tr.motorSpeed_rpm(i)*2*pi/60;
    if P.motor.useEfficiencyMap
        etaGenerating = Motor_Efficiency(tr.motorSpeed_rpm(i),-tr.motorTorque_Nm(i),P);
        etaMotoring = Motor_Efficiency(tr.motorSpeed_rpm(i),tr.motorTorque_Nm(i),P);
    else
        etaGenerating = P.motor.eta;
        etaMotoring = P.motor.eta;
    end
    regenPredicted = tr.motorTorque_Nm(i).*omega.*etaGenerating*P.motor.etaInverter;
    regenError = tr.regenPower_W(i)-regenPredicted.*regen;
    % Recompute terminal power from the actual operating point. This also
    % exposes any saturation or limit mismatch in the shared kernel.
    tractionPower = tr.motorTorque_Nm(i).*omega./(etaMotoring*P.motor.etaInverter);
    suppliedPower = regenPredicted.*regen-tractionPower.*traction;
    auxEnabled = tr.SOC(i)>P.battery.SOCmin | regen;
    dcPowertrainError = tr.batteryPower_W(i)-(suppliedPower-P.battery.Paux*auxEnabled);
    rows(k,:) = {strategies{k}.name, max([0;abs(residual(ordinary))]), ...
        sum(abs(residual(ordinary)))/3.6e6,sum(abs(residual(terminal)))/3.6e6, ...
        sum(terminal),max(abs(wheelBrakeTorque-componentTorque)), ...
        max([0;abs(tr.motorTorque_Nm(i(regen))-regenShaftTorque(regen))]), ...
        max([0;abs(tr.motorTorque_Nm(i(traction))-tractionShaftTorque(traction))]), ...
        socError,max(abs(dcError)), ...
        sum((abs(regenError)+abs(dcPowertrainError)).*h)/3.6e6};
end
T = cell2table(rows,'VariableNames',{'Strategy','PeakOrdinaryWorkResidual_J', ...
    'AbsoluteOrdinaryWorkResidual_kWh','AbsoluteTerminalWorkResidual_kWh', ...
    'TerminalIntervals','PeakWheelBrakeTorqueResidual_Nm', ...
    'PeakRegenerativeShaftTorqueResidual_Nm','PeakTractionShaftTorqueResidual_Nm', ...
    'ChargeCountingResidual_SOC','PeakTerminalPowerResidual_W', ...
    'AbsolutePowertrainElectricalResidual_kWh'});
if nargin >= 4 && ~isempty(outputFile), writetable(T,outputFile); end
end
