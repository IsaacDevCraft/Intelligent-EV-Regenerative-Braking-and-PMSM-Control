function bias=FOC_UpdateMeanCurrentBias(previous,startCurrent,endCurrent,periodMean,P)
%FOC_UPDATEMEANCURRENTBIAS Estimate repeatable PWM waveform bias for the PI.
% Subtract the linear trend between samples to retain the waveform bias.
% The estimated bias adjusts only the PI measurement, never the plant state
% or the peak-current/energy logs.
instantaneousBias=periodMean-0.5*(startCurrent+endCurrent);
w=P.meanCurrentBiasWeight;
bias=(1-w)*previous+w*instantaneousBias;
end
