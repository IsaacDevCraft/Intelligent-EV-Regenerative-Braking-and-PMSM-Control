function [bestRules, history, bestFitness] = GWO_Optimizer(objective, initialRules, opt)
%GWO_OPTIMIZER Discrete Grey Wolf Optimization over all 25 rule consequents.
rng(opt.seed,'twister');
pop = opt.population;
dim = numel(initialRules);
X = opt.lowerBound + (opt.upperBound-opt.lowerBound)*rand(pop,dim);
X(1,:) = initialRules(:)';
fit = inf(pop,1);
for i = 1:pop
    fit(i) = objective(reshape(round(X(i,:)),size(initialRules)));
end
[bestFitness,index] = min(fit);
bestVector = X(index,:);
history = zeros(opt.iterations+1,1);
history(1) = bestFitness;
for it = 1:opt.iterations
    [~,order] = sort(fit,'ascend');
    alpha = X(order(1),:);
    beta = X(order(min(2,pop)),:);
    delta = X(order(min(3,pop)),:);
    a = 2-2*(it-1)/max(opt.iterations-1,1);
    Xnew = X;
    for i = 1:pop
        r1 = rand(1,dim); r2 = rand(1,dim);
        A1 = 2*a*r1-a; C1 = 2*r2;
        Dalpha = abs(C1.*alpha-X(i,:)); X1 = alpha-A1.*Dalpha;
        r1 = rand(1,dim); r2 = rand(1,dim);
        A2 = 2*a*r1-a; C2 = 2*r2;
        Dbeta = abs(C2.*beta-X(i,:)); X2 = beta-A2.*Dbeta;
        r1 = rand(1,dim); r2 = rand(1,dim);
        A3 = 2*a*r1-a; C3 = 2*r2;
        Ddelta = abs(C3.*delta-X(i,:)); X3 = delta-A3.*Ddelta;
        Xnew(i,:) = min(max((X1+X2+X3)/3,opt.lowerBound),opt.upperBound);
    end
    X = Xnew;
    for i = 1:pop
        fit(i) = objective(reshape(round(X(i,:)),size(initialRules)));
    end
    [iterationBest,index] = min(fit);
    if iterationBest < bestFitness
        bestFitness = iterationBest;
        bestVector = X(index,:);
    end
    history(it+1) = bestFitness;
end
bestRules = reshape(min(max(round(bestVector),opt.lowerBound),opt.upperBound),size(initialRules));
end
