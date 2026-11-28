function [objective, cacheInfo] = Prepare_Optimization_Objective(cycle,P,gridStep)
%PREPARE_OPTIMIZATION_OBJECTIVE Reuse measured-equivalent rule evaluations.
% In the current plant friction fills the exact remainder of available front
% braking force. Consequently the speed trajectory and driver input are fixed
% for all blends, provided battery SOC cannot reach a traction cutout. The
% all-friction trajectory is a lower SOC bound. The upper bound assumes every
% interval can recover all wheel braking power at unity upstream efficiency,
% retains the charging efficiency, and ignores all discharge.
[~, base] = evaluate_full(P.fuzzy.originalRules,cycle,P,gridStep);
reference = struct('name','all friction','type','fixed','k',0,'rules',[]);
reference = EV_Simulate(cycle,P,reference);
t = reference.time_s;
maxWheelW = reference.brakeActual_N(1:end-1).*reference.speed_mps(1:end-1);
socMin = min(reference.SOC);
socMax = P.battery.SOC0 + P.battery.etaCharge * sum(maxWheelW.*diff(t)) / ...
    (3600*P.battery.V*P.battery.QAh);
projection = socMin > P.battery.SOCmin+1e-6 && socMax < P.battery.SOCmax-1e-6;
zAxis = 0:gridStep:0.7;
socAxis = 0.3:gridStep:0.9;
if projection
    z = reference.brakeIntensity(reference.brakeDemand_N>0);
    if isempty(z), z = 0; end
    zMargin = gridStep+1e-7; socMargin = gridStep+1e-7;
    zr = [max(0,min(z)-zMargin) min(.7,max(z)+zMargin)];
    sr = [max(.3,socMin-socMargin) min(.9,socMax+socMargin)];
    activeZ = cellfun(@(mf) supports_bound(mf,zr),P.fuzzy.zMF);
    activeSoc = cellfun(@(mf) supports_bound(mf,sr),P.fuzzy.socMF);
    active = activeZ(:) & activeSoc(:)';
    % Retain the same grid nodes as the full surface, with a one-node buffer.
    window = [find(zAxis<=zr(1),1,'last'),find(zAxis>=zr(2),1,'first'); ...
        find(socAxis<=sr(1),1,'last'),find(socAxis>=sr(2),1,'first')];
else
    active = true(5);
    window = [];
end
memo = containers.Map('KeyType','char','ValueType','double');
evaluations = 0; hits = 0;
% Confirm the bounded surface and effective-rule projection against the full
% production kernel. Use fixed deterministic matrices without touching RNG.
referenceRules = {P.fuzzy.originalRules,ones(5),5*ones(5), ...
    reshape(mod(7*(0:24)+2,5)+1,5,5), reshape(mod(3*(0:24)+4,5)+1,5,5)};
if projection
    modified = P.fuzzy.originalRules;
    modified(~active) = mod(modified(~active),5)+1;
    referenceRules{end+1} = modified;
end
errors = zeros(numel(referenceRules),1);
validationRows = cell(numel(referenceRules),5);
for i=1:numel(referenceRules)
    rules = referenceRules{i};
    if i == 1
        full = base;
        fullJ = Fitness_Function(full,P);
    else
        [fullJ,full] = evaluate_full(rules,cycle,P,gridStep);
    end
    cachedJ = evaluate(rules);
    errors(i) = abs(fullJ-cachedJ);
    maxSpeedDifference = max(abs(full.speed_mps-reference.speed_mps));
    boundsOK = min(full.SOC) >= socMin-1e-9 && max(full.SOC) <= socMax+1e-9;
    validationRows(i,:) = {i,fullJ,cachedJ,errors(i),maxSpeedDifference};
    if projection && (errors(i)>1e-9 || maxSpeedDifference>1e-8 || ~boundsOK)
        error('Optimization:ProjectionMismatch','Effective-rule reuse failed check %d.',i);
    end
end
checks = cell2table(validationRows,'VariableNames',{'Case','FullObjective', ...
    'CachedObjective','AbsoluteError','SpeedDifference_mps'});
objective = @evaluate;
cacheInfo = @read_cache;

    function J = evaluate(rules)
        key = char(double('0')+rules(active)');
        if isKey(memo,key)
            hits = hits+1;
            J = memo(key);
            return
        end
        evaluations = evaluations+1;
        controller = Build_Fuzzy_Controller('candidate',P,rules);
        controller = Prepare_Fuzzy_Controller(controller,P,gridStep,gridStep,window);
        trace = EV_Simulate(cycle,P,controller);
        J = Fitness_Function(trace,P);
        memo(key) = J;
    end

    function C = read_cache()
        C = struct('simulationCalls',evaluations,'cacheHits',hits,'activeRules',active, ...
            'projectionUsed',projection,'SOCBounds',[socMin socMax],'checks',checks);
    end
end

function active = supports_bound(mf,limits)
active = mf.p(1)<=limits(2) && mf.p(end)>=limits(1);
end

function [J,trace] = evaluate_full(rules,cycle,P,gridStep)
controller = Build_Fuzzy_Controller('candidate',P,rules);
controller = Prepare_Fuzzy_Controller(controller,P,gridStep,gridStep);
trace = EV_Simulate(cycle,P,controller);
J = Fitness_Function(trace,P);
end
