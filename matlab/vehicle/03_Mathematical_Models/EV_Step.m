function s = EV_Step(vRef, state, P, controller, dt)
%EV_STEP Shared discrete plant/controller step used by MATLAB and Simulink.
% All forces are positive magnitudes; battery current is positive on charge.
vNow = state.speed_mps;
soc = state.SOC;
previousTorque = state.previousMotorTorque_Nm;
integralError = state.driverIntegral;
errorSpeed = vRef-vNow;
rawAccel = P.driver.Kp*errorSpeed + P.driver.Ki*integralError;
accelCmd = min(max(rawAccel,-P.driver.maxDecel),P.driver.maxAccel);
nextIntegral = integralError;
if rawAccel == accelCmd || (rawAccel > P.driver.maxAccel && errorSpeed < 0) || ...
        (rawAccel < -P.driver.maxDecel && errorSpeed > 0)
    nextIntegral = integralError + errorSpeed*dt;
end

Froad = road_load(vNow,P);
% Hold a stopped vehicle at rest when the target is also zero. Without this
% static hold, residual PI integral can request fictitious braking or drive
% force after the stop has already completed.
if vNow <= 1e-9 && vRef <= 1e-9
    rawAccel = 0;
    accelCmd = 0;
    nextIntegral = 0;
    Froad = 0;
end
aBrake = max(0,-accelCmd);
z = min(max(aBrake/P.vehicle.g,0),1);
omega = P.vehicle.ig*vNow/P.vehicle.rw;
motorRpm = omega*60/(2*pi);
motorTorque = 0;
regenForce = 0;
frontMech = 0;
rearMech = 0;
brakeDemand = 0;
brakeActual = 0;
tractionForce = 0;
batteryCurrent = 0;
batteryPower = 0;
regenPower = 0;
infeasible = false;
eceViolation = false;
motorViolation = false;
currentViolation = false;
socViolation = false;
previousTorqueNext = previousTorque;
socNext = soc;

if accelCmd >= 0
    previousTorqueNext = 0;
    Frequest = max(0,P.vehicle.delta*P.vehicle.m*accelCmd + Froad);
    FzfDrive = max(0,(P.vehicle.m*P.vehicle.g*P.vehicle.b - ...
        P.vehicle.m*accelCmd*P.vehicle.h)/P.vehicle.L);
    tEffEstimate = min(P.motor.Tmax,P.motor.Pmax/max(omega,0.5));
    etaMotor = motor_eta(motorRpm,tEffEstimate,P);
    FmotorTorqueMax = P.vehicle.ig*P.motor.Tmax*P.vehicle.etaGear/P.vehicle.rw;
    FmotorPowerMax = P.motor.Pmax*P.vehicle.etaGear/max(vNow,0.5);
    if motorRpm > P.motor.nMax
        FmotorTorqueMax = 0;
        FmotorPowerMax = 0;
    end
    PdisMax = max(0,P.battery.IdischargeMax*P.battery.V-P.battery.Paux);
    FbatteryMax = PdisMax*P.vehicle.etaGear*etaMotor*P.motor.etaInverter/max(vNow,0.5);
    if soc <= P.battery.SOCmin
        FbatteryMax = 0;
    end
    Favailable = min([FmotorTorqueMax,FmotorPowerMax,FbatteryMax,P.sim.mu*FzfDrive]);
    tractionForce = min(Frequest,Favailable);
    motorTorque = tractionForce*P.vehicle.rw/(P.vehicle.ig*P.vehicle.etaGear);
    etaMotor = motor_eta(motorRpm,motorTorque,P);
    wheelPower = tractionForce*vNow;
    Pdc = wheelPower/max(P.vehicle.etaGear*etaMotor*P.motor.etaInverter,eps) + P.battery.Paux;
    if Pdc > P.battery.IdischargeMax*P.battery.V && vNow > 0
        % Protect the electrical limit using efficiency at actual torque.
        lo = 0;
        hi = tractionForce;
        for k = 1:24
            mid = (lo+hi)/2;
            torque = mid*P.vehicle.rw/(P.vehicle.ig*P.vehicle.etaGear);
            eta = motor_eta(motorRpm,torque,P);
            if mid*vNow <= PdisMax*P.vehicle.etaGear*eta*P.motor.etaInverter
                lo = mid;
            else
                hi = mid;
            end
        end
        tractionForce = lo;
        motorTorque = lo*P.vehicle.rw/(P.vehicle.ig*P.vehicle.etaGear);
        etaMotor = motor_eta(motorRpm,motorTorque,P);
        Pdc = lo*vNow/max(P.vehicle.etaGear*etaMotor*P.motor.etaInverter,eps) + P.battery.Paux;
    end
    if soc <= P.battery.SOCmin
        Pdc = 0;
    end
    Idis = min(P.battery.IdischargeMax,max(0,Pdc/P.battery.V));
    batteryCurrent = -Idis;
    batteryPower = -Idis*P.battery.V;
    socNext = soc - (Idis/P.battery.etaDischarge)*dt/(3600*P.battery.QAh);
    accelActual = (tractionForce-Froad)/(P.vehicle.delta*P.vehicle.m);
    infeasible = tractionForce+1 < Frequest;
else
    Frequest = max(0,-P.vehicle.delta*P.vehicle.m*accelCmd-Froad);
    [Ffront,Frear,Fzf,Fzr,eceMin] = Brake_Distribution(Frequest,z,aBrake,P);
    FfrontAvailable = min(Ffront,P.sim.mu*Fzf);
    FrearAvailable = min(Frear,P.sim.mu*Fzr);
    infeasible = FfrontAvailable+FrearAvailable+1 < Frequest;
    if eceMin > 0 && FfrontAvailable+1 < eceMin
        eceViolation = true;
    end
    brakeDemand = Frequest;
    k = controller_coefficient(controller,z,soc,P);
    emergencyCutout = z > 0.7;
    if emergencyCutout || soc >= P.battery.SOCmax, k = 0; end
    speedFactor = min(max((vNow*3.6-P.motor.vCutKmh)/ ...
        (P.motor.vFullKmh-P.motor.vCutKmh),0),1);
    socFactor = min(max((P.battery.SOCmax-soc)/ ...
        (P.battery.SOCmax-P.battery.SOCtaper),0),1);
    if omega > 1e-6 && motorRpm <= P.motor.nMax && ...
            speedFactor > 0 && socFactor > 0 && ~emergencyCutout
        pBatteryLimit = min(P.battery.PchargeMax,P.battery.IchargeMax*P.battery.V);
        tPowerLimit = P.motor.PregenMax/omega;
        tLimit = min(P.motor.TregenMax,tPowerLimit);
        for mapIter = 1:5
            etaRegenLimit = motor_eta(motorRpm,-tLimit,P);
            tBatteryLimit = (pBatteryLimit+P.battery.Paux)/ ...
                (etaRegenLimit*P.motor.etaInverter*omega);
            updatedLimit = min([P.motor.TregenMax,tPowerLimit,tBatteryLimit]);
            if updatedLimit == tLimit, break; end
            tLimit = updatedLimit;
        end
    else
        tLimit = 0;
    end
    tLimit = tLimit*speedFactor*socFactor;
    fRegenLimit = P.vehicle.ig*tLimit/(P.vehicle.rw*P.vehicle.etaGear);
    fRegenTarget = min(FfrontAvailable*k,fRegenLimit);
    tTarget = fRegenTarget*P.vehicle.rw*P.vehicle.etaGear/P.vehicle.ig;
    if Frequest <= 0
        torqueNow = 0;
    else
        torqueNow = previousTorque + (tTarget-previousTorque)*dt/(P.motor.tau+dt);
        torqueNow = min(max(torqueNow,0),tLimit);
    end
    fRegen = min(FfrontAvailable,torqueNow*P.vehicle.ig/ ...
        (P.vehicle.rw*P.vehicle.etaGear));
    torqueNow = fRegen*P.vehicle.rw*P.vehicle.etaGear/P.vehicle.ig;
    etaRegen = motor_eta(motorRpm,-torqueNow,P);
    pBattCharge = torqueNow*omega*etaRegen*P.motor.etaInverter;
    pBatteryLimit = min(P.battery.PchargeMax,P.battery.IchargeMax*P.battery.V);
    if pBattCharge > pBatteryLimit+P.battery.Paux
        torqueNow = limit_regen_torque(torqueNow,motorRpm,omega, ...
            pBatteryLimit+P.battery.Paux,P);
        fRegen = min(FfrontAvailable,torqueNow*P.vehicle.ig/ ...
            (P.vehicle.rw*P.vehicle.etaGear));
        torqueNow = fRegen*P.vehicle.rw*P.vehicle.etaGear/P.vehicle.ig;
        etaRegen = motor_eta(motorRpm,-torqueNow,P);
        pBattCharge = torqueNow*omega*etaRegen*P.motor.etaInverter;
    end
    previousTorqueNext = torqueNow;
    motorTorque = torqueNow;
    regenForce = fRegen;
    frontMech = max(0,FfrontAvailable-fRegen);
    rearMech = FrearAvailable;
    brakeActual = fRegen+frontMech+rearMech;
    pBattNet = pBattCharge-P.battery.Paux;
    if pBattNet >= 0
        Ich = min(P.battery.IchargeMax,pBattNet/P.battery.V);
        socNext = soc + (P.battery.etaCharge*Ich)*dt/(3600*P.battery.QAh);
    else
        Ich = max(-P.battery.IdischargeMax,pBattNet/P.battery.V);
        socNext = soc - ((-Ich)/P.battery.etaDischarge)*dt/(3600*P.battery.QAh);
    end
    batteryCurrent = Ich;
    batteryPower = Ich*P.battery.V;
    regenPower = pBattCharge;
    currentViolation = Ich > P.battery.IchargeMax+1e-8 || ...
        Ich < -P.battery.IdischargeMax-1e-8;
    motorViolation = torqueNow > tLimit+1e-8 || motorRpm > P.motor.nMax+1e-8;
    accelActual = (-brakeActual-Froad)/(P.vehicle.delta*P.vehicle.m);
end

if vNow <= 0 && accelActual < 0
    accelActual = 0;
end
nextSpeed = max(0,vNow+accelActual*dt);
if nextSpeed == 0 && vNow > 0
    accelActual = -vNow/dt;
end
if socNext < P.battery.SOCmin-1e-9 || socNext > P.battery.SOCmax+1e-9
    socViolation = true;
end
nextSOC = min(max(socNext,P.battery.SOCmin),P.battery.SOCmax);
s = struct('speed_mps',vNow,'acceleration_mps2',accelActual, ...
    'nextSpeed_mps',nextSpeed,'SOC',soc,'nextSOC',nextSOC, ...
    'nextMotorTorque_Nm',previousTorqueNext,'nextDriverIntegral',nextIntegral, ...
    'motorTorque_Nm',motorTorque,'motorSpeed_rpm',motorRpm, ...
    'regenForce_N',regenForce,'frontMechanicalForce_N',frontMech, ...
    'rearMechanicalForce_N',rearMech,'brakeDemand_N',brakeDemand, ...
    'brakeActual_N',brakeActual,'tractionForce_N',tractionForce, ...
    'batteryCurrent_A',batteryCurrent,'batteryPower_W',batteryPower, ...
    'regenPower_W',regenPower,'brakeIntensity',z,'infeasible',infeasible, ...
    'eceViolation',eceViolation,'motorViolation',motorViolation, ...
    'currentViolation',currentViolation,'socViolation',socViolation);
end

function F = road_load(v,P)
Frr = P.vehicle.m*P.vehicle.g*P.vehicle.Crr*cos(P.vehicle.gradeRad);
Faero = 0.5*P.vehicle.rho*P.vehicle.Cd*P.vehicle.Af*v^2;
Fgrade = P.vehicle.m*P.vehicle.g*sin(P.vehicle.gradeRad);
F = Frr+Faero+Fgrade;
end

function eta = motor_eta(speedRpm,torqueNm,P)
if isfield(P.motor,'useEfficiencyMap') && P.motor.useEfficiencyMap
    eta = Motor_Efficiency(speedRpm,torqueNm,P);
else
    eta = P.motor.eta;
end
end

function torque = limit_regen_torque(upperTorque,speedRpm,omega,allowedMotorElectricalW,P)
lo = 0;
hi = upperTorque;
for k = 1:24
    mid = (lo+hi)/2;
    eta = motor_eta(speedRpm,-mid,P);
    if mid*omega*eta*P.motor.etaInverter <= allowedMotorElectricalW
        lo = mid;
    else
        hi = mid;
    end
end
torque = lo;
end

function k = controller_coefficient(controller,z,soc,P)
switch lower(controller.type)
    case 'fixed'
        k = controller.k;
    case 'fuzzy'
        if isfield(controller,'lookupK')
            k = Evaluate_Fuzzy_Lookup(controller,z,soc);
        else
            k = Fuzzy_Inference(z,soc,controller.rules,P);
        end
    otherwise
        error('Unknown controller type: %s',controller.type);
end
end
