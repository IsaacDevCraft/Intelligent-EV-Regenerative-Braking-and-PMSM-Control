function slewed = FOC_SlewReference(target, previous, P)
%FOC_SLEWREFERENCE Bound the change of the peak-amplitude dq current vector.
% Interpolate along the segment to the new target, preserving its direction
% and avoiding independent axis clipping. At fixed speed and DC voltage the
% steady-state current circle and voltage ellipse are convex, so the ramp
% remains statically feasible if both endpoints are feasible.
target = target(:);
previous = previous(:);
delta = target-previous;
distance = hypot(delta(1),delta(2));
maxChange = P.refSlew_Aps*P.Ts;
if distance<=maxChange
    slewed = target;
else
    slewed = previous+(maxChange/distance)*delta;
end
end
