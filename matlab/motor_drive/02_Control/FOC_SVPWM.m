function [duty, appliedDQ, info] = FOC_SVPWM(vDQ, theta_e, Vdc)
%FOC_SVPWM Centered space-vector PWM with an ideal two-level DC-link inverter.
% The dq input and reconstructed voltage use peak phase units. Min/max
% common-mode injection centers the references. For input outside the
% modulation hexagon the voltage vector is radially scaled to its edge.
if ~isscalar(Vdc) || ~isfinite(Vdc) || Vdc<=0
    error('FOC:InvalidDCBus','Positive, finite DC bus voltage is required.');
end
phase = FOC_InversePark(vDQ,theta_e);
phaseSpan = max(phase)-min(phase);
radialScale = min(1,Vdc/max(phaseSpan,eps));
phase = radialScale*phase;
commonMode = -0.5*(max(phase)+min(phase));
duty = min(max(0.5+(phase+commonMode)/Vdc,0),1);
% Neutral-referenced phase voltage, without inaccessible zero sequence.
appliedPhase = Vdc*(duty-mean(duty));
appliedDQ = FOC_Park(appliedPhase,theta_e);
if nargout>=3
    info = struct('limited',radialScale<1-1e-12,'scale',radialScale, ...
        'commonMode_V',commonMode,'appliedPhase_V',appliedPhase, ...
        'dutyMin',min(duty),'dutyMax',max(duty));
end
end
