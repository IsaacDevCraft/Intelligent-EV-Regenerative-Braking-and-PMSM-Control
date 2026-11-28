function T = Run_Regeneration_Interlock_Check(P, strategies, outputFile)
%RUN_REGENERATION_INTERLOCK_CHECK Exercise limits at the start of braking.
rows = {};
P.sim.dt = 0.02;
for k = 1:numel(strategies)
    controller = strategies{k};
    if strcmpi(controller.type,'fuzzy')
        controller = Prepare_Fuzzy_Controller(controller,P);
    end
    for j = 1:4
        Q = P;
        decelG = 0.30;
        switch j
            case 1
                scenario = 'Full SOC regeneration inhibition';
                speedKmh = 50; soc = P.battery.SOCmax;
                priorTorque = 100;
            case 2
                scenario = 'Low-speed regeneration inhibition';
                speedKmh = P.motor.vCutKmh-0.1; soc = P.battery.SOC0;
                priorTorque = 100;
            case 3
                scenario = 'Emergency regeneration inhibition';
                speedKmh = 50; soc = P.battery.SOC0;
                priorTorque = 100;
                decelG = 0.75;
                % Isolate the cutoff from an independent axle shortfall.
                Q.sim.mu = 1.2;
            otherwise
                scenario = 'Reduced charge-power cap';
                Q.battery.PchargeMax = 4000;
                speedKmh = 90; soc = P.battery.SOC0;
                priorTorque = 0;
        end
        v = speedKmh/3.6;
        vRef = v-decelG*P.vehicle.g/P.driver.Kp;
        state = struct('speed_mps',v,'SOC',soc, ...
            'previousMotorTorque_Nm',priorTorque,'driverIntegral',0);
        result = EV_Step(vRef,state,Q,controller,Q.sim.dt);
        terminalCharge = max(0,result.batteryPower_W);
        forceError = abs(result.brakeDemand_N-result.brakeActual_N);
        ok = result.brakeDemand_N > 1 && forceError < 1 && ~result.eceViolation && ...
            ~result.motorViolation && ~result.currentViolation && ~result.socViolation;
        if j <= 3
            ok = ok && result.regenForce_N < 1e-8 && terminalCharge < 1e-8;
        else
            ok = ok && terminalCharge <= Q.battery.PchargeMax+1e-6;
            if ~strcmpi(controller.type,'fixed') || controller.k > 0
                ok = ok && terminalCharge > 0;
            end
        end
        rows(end+1,:) = {controller.name,scenario,speedKmh,soc,decelG,Q.sim.mu,priorTorque, ...
            result.regenForce_N,terminalCharge,Q.battery.PchargeMax,forceError,ok}; %#ok<AGROW>
    end
end
T = cell2table(rows,'VariableNames',{'Strategy','Scenario','BrakeStartSpeed_kmh', ...
    'BrakeStartSOC','BrakeIntensity_g','Adhesion_mu','PriorMotorTorque_Nm', ...
    'RegenerativeForce_N','TerminalChargePower_W', ...
    'ChargePowerLimit_W','BrakeForceError_N','Pass'});
if nargin >= 3 && ~isempty(outputFile), writetable(T,outputFile); end
end
