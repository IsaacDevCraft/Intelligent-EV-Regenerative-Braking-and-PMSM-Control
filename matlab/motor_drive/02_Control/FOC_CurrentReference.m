function [idRef, iqRef, info] = FOC_CurrentReference(torqueCmd, omega_m, Vdc, P)
%FOC_CURRENTREFERENCE Minimum-current reference for the signed torque command.
% The DOE IPMSM has Lq >= Ld. Currents use the amplitude-invariant Park
% convention and are expressed as phase-peak amperes. On a fixed torque
% contour, both current squared and voltage squared are convex in x=-id
% for x>=0. Find MTPA first, then use extra negative id if FW is needed.
% The constraint voltages include stator resistance at the actual speed
% and DC bus voltage. Mechanical speed is in rad/s, torque in N m.
if ~isscalar(torqueCmd) || ~isscalar(omega_m) || ~isscalar(Vdc) || ...
        ~isreal([torqueCmd,omega_m,Vdc]) || ~all(isfinite([torqueCmd,omega_m,Vdc])) || Vdc<=0
    error('FOC:InvalidReferenceInput','Torque, mechanical speed and positive Vdc must be finite scalars.');
end
if P.Rs<0 || P.Ld<=0 || P.Lq<P.Ld || P.psi<=0 || P.p<1 || ...
        P.Imax<=0 || P.Tmax<=0 || P.omegaMax<=0 || P.modReserve<=0 || P.modReserve>1
    error('FOC:InvalidReferenceParameters','Require positive IPMSM limits and Lq >= Ld.');
end
electricalSpeed = P.p*omega_m;
torqueFactor = 1.5*P.p;
saliency = P.Lq-P.Ld;
voltageLimit = P.modReserve*Vdc/sqrt(3);
current2Limit = P.Imax^2;
voltage2Limit = voltageLimit^2;
current2Tolerance = 1e-11*max(1,current2Limit);
voltage2Tolerance = 1e-11*max(1,voltage2Limit);
vdCoefficient = P.Rs^2+(electricalSpeed*P.Ld)^2;
vqCoefficient = P.Rs^2+(electricalSpeed*P.Lq)^2;
fluxSlope = electricalSpeed^2*P.Ld*P.psi;
speedLimited = abs(omega_m)>P.omegaMax*(1+1e-12);
torqueLimitApplied = abs(torqueCmd)>P.Tmax;
boundedTorque = min(max(torqueCmd,-P.Tmax),P.Tmax);
if speedLimited
    boundedTorque = 0;
end

[feasible, x, q, mtpaX, requestCurrentLimited, requestVoltageLimited] = solve_torque(boundedTorque);
if ~feasible
    % At a bus or speed for which even zero torque is infeasible, report the
    % lowest-voltage zero-torque reference on the current circle explicitly.
    [zeroFeasible, x, q, mtpaX] = solve_torque(0);
    if zeroFeasible && boundedTorque~=0
        torqueLo = 0;
        torqueHi = abs(boundedTorque);
        direction = sign(boundedTorque);
        % With a feasible zero-torque point and a convex current/voltage
        % intersection, all torques between zero and a feasible same-sign
        % point are attainable. Bisection identifies the maximum requested
        % magnitude without changing torque sign or breaching the limits.
        for iteration = 1:25
            torqueMid = 0.5*(torqueLo+torqueHi);
            [achievable, trialX, trialQ, trialMTPA] = solve_torque(direction*torqueMid);
            if achievable
                torqueLo = torqueMid;
                x = trialX;
                q = trialQ;
                mtpaX = trialMTPA;
            else
                torqueHi = torqueMid;
            end
        end
        feasible = true;
    else
        feasible = zeroFeasible;
    end
end
idRef = -x;
iqRef = q;
if nargout<3, return; end
realizedTorque = torqueFactor*(P.psi+saliency*x)*q;
voltage = voltage_at(x,q);
voltageMagnitude = hypot(voltage(1),voltage(2));
currentMagnitude = hypot(idRef,iqRef);
derated = abs(realizedTorque-torqueCmd)>max(1e-6,abs(torqueCmd)*1e-9);
info = struct('requestedTorque_Nm',torqueCmd,'boundedTorque_Nm',boundedTorque, ...
    'torqueRef_Nm',realizedTorque,'currentRef_A',currentMagnitude, ...
    'voltageRef_V',voltageMagnitude,'voltageDQ_V',voltage, ...
    'currentLimit_A',P.Imax,'voltageLimit_V',voltageLimit, ...
    'mtpaId_A',-mtpaX,'fieldWeakening',x>mtpaX+1e-6, ...
    'derated',derated,'limited',derated || speedLimited || x>mtpaX+1e-6 || ~feasible, ...
    'speedLimited',speedLimited,'torqueLimited',torqueLimitApplied, ...
    'currentLimited',requestCurrentLimited,'voltageLimited',requestVoltageLimited, ...
    'referenceFeasible',feasible, ...
    'atCurrentLimit',currentMagnitude>=P.Imax-1e-5, ...
    'atVoltageLimit',voltageMagnitude>=voltageLimit-1e-5);

    function [canMeet, a, iq, mtpa, hitCurrent, hitVoltage] = solve_torque(T)
        % For x=-id>=0, iq=t/(psi+saliency*x), t=T/(3p/2).
        % The cross term in ||v||² is 2*Rs*electricalSpeed*t (independent
        % of x). The remaining derivatives are monotone.
        t = T/torqueFactor;
        mtpa = mtpa_location(t);
        a = mtpa;
        iq = q_at(a,t);
        hitCurrent = a^2+iq^2>current2Limit+current2Tolerance;
        hitVoltage = voltage_squared(a,iq)>voltage2Limit+voltage2Tolerance;
        if hitCurrent
            canMeet = false;
            return
        end
        if ~hitVoltage
            canMeet = true;
            return
        end

        % Only x above MTPA can lower the voltage for this motor. Limit the
        % search interval to the high-x intersection of the current circle.
        maxX = P.Imax;
        if maxX^2+q_at(maxX,t)^2>current2Limit+current2Tolerance
            lo = mtpa;
            hi = maxX;
            for k = 1:25
                mid = 0.5*(lo+hi);
                if mid^2+q_at(mid,t)^2<=current2Limit+current2Tolerance
                    lo = mid;
                else
                    hi = mid;
                end
            end
            maxX = lo;
        end

        % At zero torque the minimum has a closed form. Otherwise locate
        % the voltage minimum by its derivative on the remaining interval.
        minVx = maxX;
        if t==0
            minVx = min(maxX,fluxSlope/vdCoefficient);
        elseif voltage_derivative(maxX,t)>0
            lo = mtpa;
            hi = maxX;
            for k = 1:25
                mid = 0.5*(lo+hi);
                if voltage_derivative(mid,t)<=0
                    lo = mid;
                else
                    hi = mid;
                end
            end
            minVx = 0.5*(lo+hi);
        end
        minVq = q_at(minVx,t);
        if voltage_squared(minVx,minVq)>voltage2Limit+voltage2Tolerance
            a = minVx;
            iq = minVq;
            canMeet = false;
            return
        end
        % Return the first feasible voltage point to avoid unnecessary d
        % current. The upper bracket always remains a feasible point.
        lo = mtpa;
        hi = minVx;
        for k = 1:25
            mid = 0.5*(lo+hi);
            if voltage_squared(mid,q_at(mid,t))<=voltage2Limit+voltage2Tolerance
                hi = mid;
            else
                lo = mid;
            end
        end
        a = hi;
        iq = q_at(a,t);
        canMeet = true;
    end

    function a = mtpa_location(t)
        if saliency==0 || t==0
            a = 0;
            return
        end
        % Dimensionless stationary equation r(1+r)^3=c. The chosen
        % starting point is an upper bound, so Newton approaches the
        % unique nonnegative root monotonically.
        c = (saliency*abs(t)/P.psi^2)^2;
        r = min(c,c^(1/4));
        for k = 1:12
            delta = (r*(1+r)^3-c)/((1+r)^2*(1+4*r));
            r = r-delta;
            if abs(delta)<=1e-13*(1+r), break; end
        end
        a = P.psi*r/saliency;
    end

    function qCurrent = q_at(xCurrent,t)
        qCurrent = t/(P.psi+saliency*xCurrent);
    end

    function d = voltage_derivative(xCurrent,t)
        d = vdCoefficient*xCurrent-fluxSlope- ...
            vqCoefficient*t^2*saliency/(P.psi+saliency*xCurrent)^3;
    end

    function u = voltage_at(xCurrent,qCurrent)
        u = [-P.Rs*xCurrent-electricalSpeed*P.Lq*qCurrent; ...
            P.Rs*qCurrent+electricalSpeed*(P.psi-P.Ld*xCurrent)];
    end

    function value = voltage_squared(xCurrent,qCurrent)
        vd = -P.Rs*xCurrent-electricalSpeed*P.Lq*qCurrent;
        vq = P.Rs*qCurrent+electricalSpeed*(P.psi-P.Ld*xCurrent);
        value = vd^2+vq^2;
    end
end
