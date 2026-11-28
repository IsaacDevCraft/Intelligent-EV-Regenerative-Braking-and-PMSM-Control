function abc = FOC_InversePark(dq, theta_e)
%FOC_INVERSEPARK Amplitude-invariant dq-to-three-phase transform.
% theta_e is the electrical rotor angle in radians. Returned abc has no
% zero sequence; the PWM modulator adds a common-mode component.
angle = theta_e+[0;-2*pi/3;2*pi/3];
abc = [cos(angle),-sin(angle)]*dq(:);
end
