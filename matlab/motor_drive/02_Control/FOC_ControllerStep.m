function [vDQ, duty, nextInt, info] = FOC_ControllerStep(iDQ, iRef, theta_e, omega_m, Vdc, integral, P, meanBias)
%FOC_CONTROLLERSTEP Sampled model-based PI decoupling and back-calculation.
% Integral states are voltage contributions [V]. The PI controls virtual
% voltages for two decoupled winding RL models. Trapezoidal prediction maps
% the desired next dq current into the physical inverter voltage, with
% cross coupling evaluated at the predicted midpoint rather than at the
% old current. theta_e is the center-of-period electrical rotor angle.
% meanBias optionally supplies the estimated PWM ripple bias in [A peak].
% It corrects the PI feedback toward the period mean, while the predicted
% dynamics and current guard still use the instantaneous endpoint state.
if ~isscalar(Vdc) || ~isfinite(Vdc) || Vdc<=0
    error('FOC:InvalidDCBus','Positive, finite DC bus voltage is required.');
end
iDQ = iDQ(:);
iRef = iRef(:);
integral = integral(:);
if nargin<8 || isempty(meanBias), meanBias = zeros(2,1); end
currentError = iRef-(iDQ+meanBias(:));
omega_e = P.p*omega_m;
L = [P.Ld;P.Lq];
virtualVoltage = P.Kp(:).*currentError+integral;
half = P.Ts/2;
inverseInductance = diag(1./L);
A = [-P.Rs/P.Ld,omega_e*P.Lq/P.Ld; ...
    -omega_e*P.Ld/P.Lq,-P.Rs/P.Lq];
emf = [0;omega_e*P.psi];
midpointMatrix = eye(2)-half*A;
% Predicted current with voltage held in the rotating frame at its
% midpoint: iNext = freeCurrent + voltageToCurrent * appliedVoltage.
voltageToCurrent = P.Ts*(midpointMatrix\inverseInductance);
freeCurrent = midpointMatrix\((eye(2)+half*A)*iDQ-P.Ts*inverseInductance*emf);
desired = iDQ+P.Ts*(virtualVoltage-P.Rs*iDQ)./(L+half*P.Rs);
requested = voltageToCurrent\(desired-freeCurrent);

planningLimit = P.modReserve*Vdc/sqrt(3);
voltageLimit = Vdc/sqrt(3);
currentLimit = P.Imax;
% The static reference reserves voltage for transients. This inner loop
% may use the reserved headroom up to the same physical SVPWM limit.
desiredMagnitude = hypot(desired(1),desired(2));
bounded = desired*min(1,currentLimit/max(desiredMagnitude,eps));
[limited,predicted,voltageLimited] = closest_current( ...
    bounded,freeCurrent,voltageToCurrent,voltageLimit);
currentLimited = desiredMagnitude>currentLimit+1e-9;
if hypot(predicted(1),predicted(2))>currentLimit+1e-9
    currentLimited = true;
    % Find the smallest current reachable inside the voltage disk. If
    % feasible, join it to the desired prediction and stop at the current
    % circle. If not, return the minimum-current action and flag it.
    [safeVoltage,safeCurrent] = closest_current( ...
        [0;0],freeCurrent,voltageToCurrent,voltageLimit);
    if hypot(safeCurrent(1),safeCurrent(2))<currentLimit
        change = predicted-safeCurrent;
        linear = 2*dot(safeCurrent,change);
        quadratic = dot(change,change);
        constant = dot(safeCurrent,safeCurrent)-currentLimit^2;
        fraction = 2*(-constant)/(linear+sqrt(linear^2-4*quadratic*constant));
        if ~isfinite(fraction) || fraction<0 || fraction>1
            fraction = (-linear+sqrt(linear^2-4*quadratic*constant))/(2*quadratic);
        end
        fraction = min(max(fraction,0),1);
        limited = safeVoltage+fraction*(limited-safeVoltage);
    else
        limited = safeVoltage;
    end
end
[duty,vDQ] = FOC_SVPWM(limited,theta_e,Vdc);
predicted = freeCurrent+voltageToCurrent*vDQ;
% Map the achieved next current to the PI's virtual RL frame before
% back-calculation. A physical dq voltage difference would couple the
% independent PI states when the inverter is saturated.
achievedVirtualVoltage = L.*(predicted-iDQ)/P.Ts+P.Rs*(predicted+iDQ)/2;
backCalculation = P.Kaw*(achievedVirtualVoltage-virtualVoltage);
nextInt = integral+P.Ts*(P.Ki(:).*currentError+backCalculation);
if nargout>=4
    requestedMagnitude = hypot(requested(1),requested(2));
    scale = min(1,hypot(vDQ(1),vDQ(2))/max(requestedMagnitude,eps));
    predictedMagnitude = hypot(predicted(1),predicted(2));
    info = struct('currentError_A',currentError,'meanFeedbackBias_A',meanBias(:), ...
        'feedforward_V',requested-virtualVoltage, ...
        'requestedVoltageDQ_V',requested,'limitedVoltageDQ_V',limited, ...
        'voltageLimit_V',voltageLimit,'appliedVoltageDQ_V',vDQ, ...
        'planningVoltageLimit_V',planningLimit, ...
        'voltageUtilization',hypot(vDQ(1),vDQ(2))/voltageLimit, ...
        'saturated',voltageLimited || currentLimited,'voltageScale',scale, ...
        'voltageLimited',voltageLimited,'currentLimited',currentLimited, ...
        'predictedCurrentDQ_A',predicted,'predictedCurrent_A',predictedMagnitude, ...
        'predictedCurrentFeasible',predictedMagnitude<=currentLimit+1e-6, ...
        'antiwindupCorrection_Vps',backCalculation);
end
end

function [v,current,limited] = closest_current(desired,freeCurrent,G,voltageLimit)
% On the voltage boundary, the Euclidean current-error minimizer obeys
% (G'*G+lambda*I)*v=G'*(desired-freeCurrent) for lambda>0.
error = desired-freeCurrent;
v = G\error;
limited = hypot(v(1),v(2))>voltageLimit;
if limited
    H = G.'*G;
    b = G.'*error;
    lo = 0;
    hi = norm(b)/voltageLimit;
    for j = 1:24
        midpoint = 0.5*(lo+hi);
        candidate = solve_shifted(H,b,midpoint);
        if hypot(candidate(1),candidate(2))>voltageLimit
            lo = midpoint;
        else
            hi = midpoint;
        end
    end
    v = solve_shifted(H,b,hi);
end
current = freeCurrent+G*v;
end

function v = solve_shifted(H,b,lambda)
h11 = H(1,1)+lambda;
h22 = H(2,2)+lambda;
h12 = H(1,2);
determinant = h11*h22-h12^2;
v = [(h22*b(1)-h12*b(2));(h11*b(2)-h12*b(1))]/determinant;
end
