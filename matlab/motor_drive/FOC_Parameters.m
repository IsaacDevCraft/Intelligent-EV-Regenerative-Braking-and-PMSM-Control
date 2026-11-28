function P=FOC_Parameters(Vdc,fPWM)
%FOC_PARAMETERS ORNL/DOE 2015 BMW i3-derived emulator and bench settings.
% DOE FY2017 VTO Electrification APR, section I.6:
% Table I.6-1 (printed p.37), test matrix p.40, measured examples p.41.
if nargin<1 || isempty(Vdc), Vdc=400; end
if nargin<2 || isempty(fPWM), fPWM=10000; end
validateattributes(Vdc,{'numeric'},{'scalar','real','finite','positive'});
validateattributes(fPWM,{'numeric'},{'scalar','real','finite','positive'});
P=struct('Rs',5.2e-3,'Ld',50e-6,'Lq',250e-6,'psi',0.03754, ...
    'p',6,'J',6.44e-3,'B',0.01);
P.Vdc=Vdc;
P.fPWM=fPWM;
P.Ts=1/fPWM;
P.Tmax=100;                         % Maximum published test request, not a motor rating.
P.omegaMax=9000*2*pi/60;            % Maximum published test speed.
P.nominalTorque=150;
P.nominalPower=75000;
P.nominalMechanicalSpeed=500;
P.nominalPhasePeakVoltage=112.62;
P.modReserve=0.95;                  % Controller design margin, not a hardware parameter.
P.nSwitchSubsteps=40;               % Numerical setting; doubled in convergence tests.
P.bandwidthHz=fPWM/20;              % Design choice, checked in sampled-loop simulations.
P.refSlew_Aps=10000;                % Vector reference ramp; 1 A per nominal PWM period.
P.meanCurrentBiasWeight=0.15;       % PWM-synchronous mean correction filter weight.
w=2*pi*P.bandwidthHz;
P.Kp=[P.Ld;P.Lq]*w;
P.Ki=P.Rs*w*[1;1];
P.Kaw=w;

% The published emulator table gives no phase-current ceiling. Define the
% study envelope using the minimum current needed for the largest requested
% torque in the DOE test matrix. This is a reference limit, not a trip rating.
torqueFactor=1.5*P.p;
iqAtZeroD=P.Tmax/(torqueFactor*P.psi);
currentSquared=@(id)id.^2+(P.Tmax./ ...
    (torqueFactor*(P.psi+(P.Ld-P.Lq).*id))).^2;
id=fminbnd(currentSquared,-iqAtZeroD,0,optimset('TolX',1e-10));
P.Imax=sqrt(currentSquared(id));
end
