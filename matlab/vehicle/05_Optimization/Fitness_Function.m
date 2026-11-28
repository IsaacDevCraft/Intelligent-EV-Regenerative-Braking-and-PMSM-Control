function [J,terms] = Fitness_Function(trace, P)
%FITNESS_FUNCTION Fixed-scale normalized multi-objective minimization.
% Weights/scales are proposed design choices, not Li et al.'s published J.
m = trace.metrics;
w = P.objective.weights;
e = m.RecoveredEnergy_kWh/P.objective.energyScaleKWh;
v = m.SpeedRMSE_kmh/P.objective.speedScaleKmh;
j = m.JerkRMS_mPerS3/P.objective.jerkScale;
l = m.PowertrainLoss_kWh/P.objective.lossScaleKWh;
% Flags are associated with integration intervals. Normalize both counts
% so a change in sampling resolution does not multiply penalty magnitude.
nSteps = max(numel(trace.time_s)-1,1);
terms = struct('RecoveredEnergyTerm',-w(1)*e,'TrackingTerm',w(2)*v, ...
    'JerkTerm',w(3)*j,'PowertrainLossTerm',w(4)*l, ...
    'InfeasibilityPenaltyTerm',P.objective.infeasibilityPenalty*m.InfeasibleSamples/nSteps, ...
    'ConstraintPenaltyTerm',P.objective.violationPenalty*m.ConstraintViolations/nSteps);
J = terms.RecoveredEnergyTerm + terms.TrackingTerm + terms.JerkTerm + ...
    terms.PowertrainLossTerm + terms.InfeasibilityPenaltyTerm + terms.ConstraintPenaltyTerm;
terms.Total = J;
end
