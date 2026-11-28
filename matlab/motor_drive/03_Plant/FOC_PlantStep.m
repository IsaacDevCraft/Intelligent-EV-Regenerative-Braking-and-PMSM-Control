function [next,log] = FOC_PlantStep(state,duty,omega_m,Vdc,P,variant)
%FOC_PLANTSTEP Integrate a dq PMSM over one inverter command period.
% State is [id; iq; theta_e], using amplitude-invariant Park coordinates
% with peak amperes. omega_m is externally imposed in rad/s. P supplies
% Rs, Ld, Lq, psi, p, Ts, and nSwitchSubsteps. nAverageSubsteps and
% captureWaveform are optional. Vdc is a constant terminal voltage.
%
% Power and energy are signed positive from DC to AC to the machine, then
% from the electromagnetic field to the shaft. Regeneration is negative
% in Eac, Edc, Eem and Te at positive speed. The inverter is ideal; the
% model omits dead time, semiconductor voltage drops and device losses.
if nargin < 6 || isempty(variant), variant = 'averaged'; end
state = state(:);
duty = duty(:);
assert(numel(state)==3 && numel(duty)==3 && all(isfinite(state)) && ...
    all(isfinite(duty)) && isreal(state) && isreal(duty), ...
    'FOC_PlantStep:InvalidSize','State and duty must be finite real three-vectors.');
assert(all(duty>=-1e-12 & duty<=1+1e-12) && ...
    isscalar(omega_m) && isfinite(omega_m) && isreal(omega_m) && ...
    isscalar(Vdc) && isfinite(Vdc) && isreal(Vdc) && Vdc>=0, ...
    'FOC_PlantStep:InvalidInput','Duty must be within [0,1]; speed and DC voltage must be finite.');
duty = min(max(duty,0),1);
switch lower(char(variant))
    case 'averaged'
        switching = false;
        n = 1;
        if isfield(P,'nAverageSubsteps'), n = P.nAverageSubsteps; end
    case 'switching'
        switching = true;
        n = P.nSwitchSubsteps;
    otherwise
        error('FOC_PlantStep:UnknownVariant','Expected averaged or switching, got %s.',char(variant));
end
assert(isscalar(n) && isfinite(n) && n>=1 && n==floor(n), ...
    'FOC_PlantStep:InvalidSubsteps','Substep count must be a positive integer.');
capture = isfield(P,'captureWaveform') && P.captureWaveform;
T = P.Ts;
grid = linspace(0,T,n+1);
if switching
    % A triangular carrier of abs(2t/T - 1) yields one centered high pulse
    % of width duty*T. Split at exact PWM transitions as well as the
    % integration grid so gate area equals the requested duty.
    onTimes = (1-duty)*T/2;
    offTimes = (1+duty)*T/2;
    grid = unique([grid,onTimes.',offTimes.']);
    grid = grid([true,diff(grid)>16*eps(T)]);
    grid(end) = T;
end
h = diff(grid);
midTime = 0.5*(grid(1:end-1)+grid(2:end));
omega_e = P.p*omega_m;
offset = [0; -2*pi/3; 2*pi/3];
theta = state(3)+omega_e*midTime+offset;
ct = cos(theta);
st = sin(theta);
if switching
    poleFraction = double(midTime>=onTimes & midTime<offTimes);
else
    poleFraction = repmat(duty,1,numel(h));
end
phaseV = Vdc*(poleFraction-mean(poleFraction,1));
vd = (2/3)*sum(ct.*phaseV,1);
vq = -(2/3)*sum(st.*phaseV,1);

% DQ differential equation is linear in current over a prescribed speed
% interval. Implicit midpoint has exact discrete quadratic-energy balance
% for the inductances and avoids conditioning explicit Euler at coarse h.
a = -P.Rs/P.Ld;
b = omega_e*P.Lq/P.Ld;
c = -omega_e*P.Ld/P.Lq;
d = -P.Rs/P.Lq;
half = h/2;
m11 = 1-half*a;
m12 = -half*b;
m21 = -half*c;
m22 = 1-half*d;
determinant = m11.*m22-m12.*m21;
rhsD = half.*(vd/P.Ld);
rhsQ = half.*((vq-omega_e*P.psi)/P.Lq);
count = numel(h);
id = state(1); iq = state(2);
energy = zeros(4,1); % AC, DC, copper, electromechanical
meanDqTime = zeros(2,1);
meanTeTime = 0;
phaseTime = zeros(3,1);
startCurrent = phase_current(id,iq,state(3),offset);
minPhase = startCurrent; maxPhase = startCurrent;
minDq = [id;iq]; maxDq = minDq;
peakPhase = max(abs(startCurrent));
peakDq = hypot(id,iq);
peakVoltage = max(hypot(vd,vq));
if capture
    waveDQ = zeros(2,count+1);
    wavePhase = zeros(3,count+1);
    waveTorque = zeros(1,count+1);
    waveIdc = zeros(1,count);
    waveDQ(:,1) = [id;iq];
    wavePhase(:,1) = startCurrent;
    waveTorque(1) = torque(id,iq,P);
end
for k = 1:count
    r1 = id+rhsD(k);
    r2 = iq+rhsQ(k);
    idMid = (m22(k)*r1-m12(k)*r2)/determinant(k);
    iqMid = (m11(k)*r2-m21(k)*r1)/determinant(k);
    id = 2*idMid-id;
    iq = 2*iqMid-iq;
    iPhaseMid = ct(:,k)*idMid-st(:,k)*iqMid;
    dcCurrent = dot(poleFraction(:,k),iPhaseMid);
    Te = torque(idMid,iqMid,P);
    Pac = 1.5*(vd(k)*idMid+vq(k)*iqMid);
    Pcu = 1.5*P.Rs*(idMid^2+iqMid^2);
    energy = energy + h(k)*[Pac;Vdc*dcCurrent;Pcu;Te*omega_m];
    meanDqTime = meanDqTime+h(k)*[idMid;iqMid];
    meanTeTime = meanTeTime+h(k)*Te;
    phaseTime = phaseTime+h(k)*iPhaseMid;
    tEnd = state(3)+omega_e*grid(k+1);
    iPhaseEnd = phase_current(id,iq,tEnd,offset);
    minPhase = min(minPhase,min(iPhaseMid,iPhaseEnd));
    maxPhase = max(maxPhase,max(iPhaseMid,iPhaseEnd));
    minDq = min(minDq,[id;iq]);
    maxDq = max(maxDq,[id;iq]);
    peakPhase = max(peakPhase,max(abs([iPhaseMid;iPhaseEnd])));
    peakDq = max(peakDq,hypot(id,iq));
    if capture
        waveDQ(:,k+1) = [id;iq];
        wavePhase(:,k+1) = iPhaseEnd;
        waveTorque(k+1) = torque(id,iq,P);
        waveIdc(k) = dcCurrent;
    end
end

next = [id;iq;mod(state(3)+omega_e*T,2*pi)];
dWmag = 0.75*(P.Ld*(id^2-state(1)^2)+P.Lq*(iq^2-state(2)^2));
meanDq = meanDqTime/T;
endPhase = phase_current(id,iq,next(3),offset);
log = struct('Eac',energy(1),'Edc',energy(2),'Ecu',energy(3), ...
    'Eem',energy(4),'dWmag',dWmag, ...
    'residual',energy(2)-energy(3)-energy(4)-dWmag, ...
    'dqResidual',energy(1)-energy(3)-energy(4)-dWmag, ...
    'inverterResidual',energy(2)-energy(1), ...
    'Te',meanTeTime/T,'TeFinal',torque(id,iq,P), ...
    'id',id,'iq',iq,'idEnd',id,'iqEnd',iq,'idMean',meanDq(1),'iqMean',meanDq(2), ...
    'idRipple',maxDq(1)-minDq(1),'iqRipple',maxDq(2)-minDq(2), ...
    'phaseCurrentFinal_A',endPhase,'phaseCurrentMean_A',phaseTime/T, ...
    'phaseIMin',minPhase,'phaseIMax',maxPhase, ...
    'phaseCurrentRipple_A',maxPhase-minPhase,'peakPhaseCurrent_A',peakPhase, ...
    'peakDqCurrent_A',peakDq,'peakDqVoltage_V',peakVoltage, ...
    'averageDuty',poleFraction*h(:)/T,'integrationSubsteps',count);
if capture
    log.waveform = struct('time_s',grid(:),'midTime_s',midTime(:), ...
        'dqCurrent_A',waveDQ.','phaseCurrent_A',wavePhase.', ...
        'torque_Nm',waveTorque(:),'phaseVoltage_V',phaseV.', ...
        'poleFraction',poleFraction.','dcCurrent_A',waveIdc(:));
end
end

function t = torque(id,iq,P)
t = 1.5*P.p*(P.psi+(P.Ld-P.Lq)*id)*iq;
end

function phase = phase_current(id,iq,theta,offset)
angle = theta+offset;
phase = cos(angle)*id-sin(angle)*iq;
end
