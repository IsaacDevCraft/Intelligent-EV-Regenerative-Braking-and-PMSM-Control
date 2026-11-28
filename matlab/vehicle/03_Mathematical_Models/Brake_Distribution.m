function [frontReq, rearReq, Fzf, Fzr, eceFrontMin] = Brake_Distribution(Ftotal, z, aBrake, P)
%BRAKE_DISTRIBUTION Li et al. piecewise I-curve/ECE axle split.
% Source: Li et al. (2026), Eqs. (8)-(15), PDF pp. 5-8. The published
% distributions use G*z; this implementation preserves their axle split
% ratios while scaling by Ftotal to account for road loads in the vehicle
% force balance. The Eq. (13) intercept is mass-scaled from the published
% 1750 kg reference vehicle for the mass sensitivity cases.
v = P.vehicle;
G = v.m*v.g;
z = min(max(z,0),1);
Ftotal = max(Ftotal,0);
Fideal = G*z;
eceFrontMin = 0;

if z <= 1e-12 || Ftotal <= 0
    frontShare = 1;
else
    if z <= 0.1
        FfrontIdeal = Fideal;                         % AB, Eq. (9)
    elseif z <= 0.10536
        FfrontIdeal = 0.1*G;                          % BC, Eq. (10)
    elseif z <= 0.46
        FfrontIdeal = 0.94913*Fideal;                 % CD, Eq. (11)
    elseif z <= 0.6
        intercept = 6723.14*(v.m/1750);
        FfrontIdeal = (Fideal+intercept)/(1+0.9515);  % DE, Eq. (13)
    elseif z <= 0.7
        phi = 0.7;
        slope = (v.L-phi*v.h)/(phi*v.h);
        FfrontIdeal = (Fideal+G*v.b/v.h)/(1+slope);   % EF, Eq. (14)
    else
        FfrontIdeal = Fideal*(v.b+z*v.h)/v.L;         % Emergency, Eq. (15)
    end
    frontShare = min(max(FfrontIdeal/max(Fideal,eps),0),1);
end

frontReq = frontShare*Ftotal;
if z > 0.2 && z < 0.8 && z > 1e-12
    publishedFloor = G*(z+0.07)*(v.b+z*v.h)/(0.85*v.L);
    eceShare = min(publishedFloor/max(Fideal,eps),1);
    % Return the force threshold on the same basis used to allocate Ftotal.
    eceFrontMin = eceShare*Ftotal;
    frontReq = max(frontReq,eceFrontMin);
end
frontReq = min(max(frontReq,0),Ftotal);
rearReq = Ftotal-frontReq;
Fzf = max(0,(G*v.b + v.m*aBrake*v.h)/v.L);
Fzr = max(0,(G*v.a - v.m*aBrake*v.h)/v.L);
end
