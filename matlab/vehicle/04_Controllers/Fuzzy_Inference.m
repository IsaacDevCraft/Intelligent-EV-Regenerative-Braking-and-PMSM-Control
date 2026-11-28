function k = Fuzzy_Inference(z, soc, rules, P)
%FUZZY_INFERENCE Mamdani min/max inference with centroid defuzzification.
% Rule row is braking-intensity level VL..VH; column is SOC level VL..VH.
z = min(max(z,0),0.7);
soc = min(max(soc,0.3),0.9);
muZ = zeros(1,5);
muS = zeros(1,5);
for i = 1:5
    muZ(i) = membership(z, P.fuzzy.zMF{i});
    muS(i) = membership(soc, P.fuzzy.socMF{i});
end
x = linspace(0,1,201);
aggregate = zeros(size(x));
firing = min(muZ(:),muS(:)');
for outputTerm = 1:5
    strength = max(firing(rules == outputTerm),[],'all');
    if ~isempty(strength) && strength > 0
        outputSet = membership(x,P.fuzzy.kMF{outputTerm});
        aggregate = max(aggregate,min(strength,outputSet));
    end
end
area = trapz(x,aggregate);
if area <= eps
    k = 0;
else
    k = trapz(x,x.*aggregate) / area;
end
k = min(max(k,0),1);
end

function mu = membership(x, mf)
p = mf.p;
switch mf.type
    case 'trimf'
        mu = max(min((x-p(1))./(p(2)-p(1)+eps), ...
            (p(3)-x)./(p(3)-p(2)+eps)),0);
    case 'trapmf'
        rise = (x-p(1))./(p(2)-p(1)+eps);
        fall = (p(4)-x)./(p(4)-p(3)+eps);
        mu = max(min(min(rise,1),min(fall,1)),0);
        mu(x >= p(2) & x <= p(3)) = 1;
    otherwise
        error('Unsupported membership function type: %s', mf.type);
end
mu = min(max(mu,0),1);
end
