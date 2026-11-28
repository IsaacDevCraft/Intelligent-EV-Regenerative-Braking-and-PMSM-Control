function T = Run_Stopping_Reference_Check(P, strategies, outputFile)
%RUN_STOPPING_REFERENCE_CHECK Check against the exact constant-deceleration stop.
% For this test only, remove road loads and integral feedback. A constructed
% reference speed produces the prescribed constant acceleration at each step.
P.vehicle.Crr = 0;
P.vehicle.Cd = 0;
P.vehicle.gradeRad = 0;
P.driver.Ki = 0;
P.sim.mu = P.road.muDry;
decel = 0.30*P.vehicle.g;
rows = {};
for step = [0.1 0.02]
    P.sim.dt = step;
    for targetKmh = [10 50 100]
        v0 = targetKmh/3.6;
        referenceDistance = v0^2/(2*decel);
        referenceTime = v0/decel;
        for j = 1:numel(strategies)
            controller = strategies{j};
            if strcmpi(controller.type,'fuzzy')
                controller = Prepare_Fuzzy_Controller(controller,P);
            end
            state = struct('speed_mps',v0,'SOC',P.battery.SOC0, ...
                'previousMotorTorque_Nm',0,'driverIntegral',0);
            x = 0; t = 0; peakDemandGap = 0; n = 0;
            while state.speed_mps > 0 && n < ceil(2*referenceTime/step)+1
                v = state.speed_mps;
                vRef = v-decel/P.driver.Kp;
                s = EV_Step(vRef,state,P,controller,step);
                peakDemandGap = max(peakDemandGap,s.brakeDemand_N-s.brakeActual_N);
                h = step;
                if s.nextSpeed_mps == 0 && s.brakeActual_N > 0
                    % Estimate the instant within the last interval from
                    % the measured decelerating force before speed clipping.
                    actualDecel = s.brakeActual_N/(P.vehicle.delta*P.vehicle.m);
                    h = min(step,v/actualDecel);
                end
                x = x + 0.5*(v+s.nextSpeed_mps)*h;
                t = t+h;
                n = n+1;
                state = struct('speed_mps',s.nextSpeed_mps,'SOC',s.nextSOC, ...
                    'previousMotorTorque_Nm',s.nextMotorTorque_Nm, ...
                    'driverIntegral',s.nextDriverIntegral);
            end
            rows(end+1,:) = {controller.name,targetKmh,step, ...
                referenceDistance,x,abs(x-referenceDistance),referenceTime,t, ...
                abs(t-referenceTime),peakDemandGap,state.speed_mps==0}; %#ok<AGROW>
        end
    end
end
T = cell2table(rows,'VariableNames',{'Strategy','StartSpeed_kmh','TimeStep_s', ...
    'ReferenceDistance_m','SimulatedDistance_m','AbsoluteDistanceError_m', ...
    'ReferenceStoppingTime_s','SimulatedStoppingTime_s','AbsoluteTimeError_s', ...
    'MaximumUnmetBrakeForce_N','ReachedRest'});
if nargin >= 3 && ~isempty(outputFile), writetable(T,outputFile); end
end
