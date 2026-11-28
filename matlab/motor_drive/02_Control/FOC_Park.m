function dq = FOC_Park(abc, theta_e)
%FOC_PARK Amplitude-invariant three-phase-to-dq transform.
% theta_e is the electrical rotor angle in radians. Zero sequence is
% rejected, and the q axis uses the negative sine convention.
angle = theta_e+[0;-2*pi/3;2*pi/3];
dq = (2/3)*[cos(angle).';-sin(angle).']*abc(:);
end
