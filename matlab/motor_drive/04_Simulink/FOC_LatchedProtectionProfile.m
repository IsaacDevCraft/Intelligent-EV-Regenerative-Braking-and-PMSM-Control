function source=FOC_LatchedProtectionProfile(profile,Ts)
%FOC_LATCHEDPROTECTIONPROFILE Put workspace changes between sample edges.
% A frame whose time is on a control tick is consumed on that tick. With
% From Workspace interpolation off, positioning its source timestamp one
% quarter-period before that tick avoids floating-point ordering ties.
% This does not advance a change to an earlier discrete control interval.
tick=ceil(profile(:,1)/Ts-1e-5);
% If more than one requested row lands on a tick, the last frame wins.
take=find([diff(tick)~=0;true]);
source=profile(take,:);
source(:,1)=max(0,(tick(take)-0.25)*Ts);
end
