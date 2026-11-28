function [bestRules, history, bestFitness] = PSO_Optimizer(objective, initialRules, opt)
%PSO_OPTIMIZER Integer-coded global-best particle swarm for 25 fuzzy rules.
rng(opt.seed,'twister');
pop = opt.population;
dim = numel(initialRules);
X = opt.lowerBound + (opt.upperBound-opt.lowerBound)*rand(pop,dim);
X(1,:) = initialRules(:)';
V = zeros(pop,dim);
pBest = X;
pFit = inf(pop,1);
for i = 1:pop
    pFit(i) = objective(reshape(round(X(i,:)),size(initialRules)));
end
[bestFitness,index] = min(pFit);
gBest = X(index,:);
history = zeros(opt.iterations+1,1);
history(1) = bestFitness;
for it = 1:opt.iterations
    fraction = (it-1)/max(opt.iterations-1,1);
    w = opt.inertiaStart + (opt.inertiaEnd-opt.inertiaStart)*fraction;
    for i = 1:pop
        r1 = rand(1,dim);
        r2 = rand(1,dim);
        V(i,:) = w*V(i,:) + opt.cognitive*r1.*(pBest(i,:)-X(i,:)) + ...
            opt.social*r2.*(gBest-X(i,:));
        V(i,:) = min(max(V(i,:),-opt.maxVelocity),opt.maxVelocity);
        X(i,:) = min(max(X(i,:)+V(i,:),opt.lowerBound),opt.upperBound);
        candidate = reshape(round(X(i,:)),size(initialRules));
        fitness = objective(candidate);
        if fitness < pFit(i)
            pFit(i) = fitness;
            pBest(i,:) = X(i,:);
        end
    end
    [iterationBest,index] = min(pFit);
    if iterationBest < bestFitness
        bestFitness = iterationBest;
        gBest = pBest(index,:);
    end
    history(it+1) = bestFitness;
end
bestRules = reshape(min(max(round(gBest),opt.lowerBound),opt.upperBound),size(initialRules));
end
