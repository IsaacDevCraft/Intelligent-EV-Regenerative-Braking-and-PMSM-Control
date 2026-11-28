function T=Run_Cycle_Equipment_Constraints(outputDir)
%RUN_CYCLE_EQUIPMENT_CONSTRAINTS Recompute limits from the saved trajectories.
% Excludes terminal interval placeholders. Re-evaluates front/rear tire
% capacity and ECE floor at the monitored braking intensity and adhesion.
root=fileparts(fileparts(mfilename('fullpath')));
if nargin<1 || isempty(outputDir), outputDir=fullfile(root,'08_Results','generated'); end
train=load(fullfile(outputDir,'Simulation_Results.mat'),'results','P');
held=load(fullfile(outputDir,'Heldout_Cycle_Results.mat'),'suite','P');
records=cell(0,1);
for i=1:numel(train.results)
    result=train.results(i);
    records{end+1}=evaluate('UDDS',result.Name,result.Trace,train.P); %#ok<AGROW>
end
for c=1:numel(held.suite.cycleNames)
    name=held.suite.cycleNames{c};
    traces=held.suite.traces.(matlab.lang.makeValidName(name));
    for i=1:numel(traces)
        records{end+1}=evaluate(name,held.suite.strategyNames{i},traces{i},held.P); %#ok<AGROW>
    end
end
T=struct2table(vertcat(records{:}));
writetable(T,fullfile(outputDir,'Cycle_Equipment_Constraints.csv'));
save(fullfile(outputDir,'Cycle_Equipment_Constraints.mat'),'T');
fprintf('Cycle equipment limits: %d/%d strategy-cycle cases passed.\n',nnz(T.Pass),height(T));
end

function R=evaluate(name,strategy,tr,P)
q=(1:numel(tr.time_s)-1)';
z=tr.brakeIntensity(q);
v=tr.speed_mps(q);
soc=tr.SOC(q);
T=abs(tr.motorTorque_Nm(q));
rpm=tr.motorSpeed_rpm(q);
omega=rpm*2*pi/60;
drive=tr.tractionForce_N(q)>1e-10;
gen=tr.regenForce_N(q)>1e-10;
braking=tr.brakeDemand_N(q)>1e-10;
curr=tr.batteryCurrent_A(q);
charge=max(tr.batteryPower_W(q),0);
preCapCharge=max(tr.regenPower_W(q)-P.battery.Paux,0);
speedFactor=min(max((3.6*v-P.motor.vCutKmh)/(P.motor.vFullKmh-P.motor.vCutKmh),0),1);
socFactor=min(max((P.battery.SOCmax-soc)/(P.battery.SOCmax-P.battery.SOCtaper),0),1);
TgenMax=min(P.motor.TregenMax,P.motor.PregenMax./max(omega,eps)).*speedFactor.*socFactor;
TgenMax(z>0.7 | rpm>P.motor.nMax)=0;
TdriveMax=min(P.motor.Tmax,P.motor.Pmax./max(omega,eps));
TdriveMax(rpm>P.motor.nMax)=0;
front=tr.regenForce_N(q)+tr.frontMechanicalForce_N(q);
rear=tr.rearMechanicalForce_N(q);
capFront=zeros(nnz(braking),1);
capRear=capFront;
frontMin=capFront;
indices=find(braking);
for i=1:numel(indices)
    k=indices(i);
    [~,~,Fzf,Fzr,eceFloor]=Brake_Distribution(tr.brakeDemand_N(q(k)),z(k),z(k)*P.vehicle.g,P);
    capFront(i)=P.sim.mu*Fzf;
    capRear(i)=P.sim.mu*Fzr;
    frontMin(i)=eceFloor;
end
limit=min(P.battery.PchargeMax,P.battery.IchargeMax*P.battery.V);
R=struct('Cycle',string(name),'Strategy',string(strategy), ...
    'PeakTractionTorque_Nm',max0(T(drive)),'PeakRegenTorque_Nm',max0(T(gen)), ...
    'PeakActiveMotorSpeed_rpm',max0(rpm(drive|gen)), ...
    'PeakTractionShaftPower_W',max0(T(drive).*omega(drive)), ...
    'PeakRegenShaftPower_W',max0(T(gen).*omega(gen)), ...
    'MaxDriveTorqueEnvelopeExcess_Nm',max0(T(drive)-TdriveMax(drive)), ...
    'MaxRegenTorqueEnvelopeExcess_Nm',max0(T(gen)-TgenMax(gen)), ...
    'PeakChargeCurrent_A',max0(curr),'PeakDischargeCurrent_A',max0(-curr), ...
    'PeakChargePower_W',max0(charge),'PeakPreClipChargePower_W',max0(preCapCharge), ...
    'MinimumSOC',min(tr.SOC),'MaximumSOC',max(tr.SOC), ...
    'PeakAxleLimitExcess_N',max0([front(braking)-capFront;rear(braking)-capRear]), ...
    'PeakFrontFloorShortfall_N',max0(frontMin-front(braking)), ...
    'PeakUnmetBrakeForce_N',max0(tr.brakeDemand_N(q)-tr.brakeActual_N(q)), ...
    'PeakBrakeSplitResidual_N',max(abs(tr.brakeActual_N(q)-front-rear)), ...
    'PeakNegativeFrictionForce_N',max0([-tr.frontMechanicalForce_N(q);-rear]));
R.Pass=R.MaxDriveTorqueEnvelopeExcess_Nm<1e-6 && R.MaxRegenTorqueEnvelopeExcess_Nm<1e-6 && ...
    R.PeakActiveMotorSpeed_rpm<=P.motor.nMax+1e-6 && ...
    R.PeakTractionShaftPower_W<=P.motor.Pmax+1e-6 && R.PeakRegenShaftPower_W<=P.motor.PregenMax+1e-6 && ...
    R.PeakChargeCurrent_A<=P.battery.IchargeMax+1e-6 && R.PeakDischargeCurrent_A<=P.battery.IdischargeMax+1e-6 && ...
    R.PeakChargePower_W<=limit+1e-5 && R.PeakPreClipChargePower_W<=limit+1e-5 && ...
    R.MinimumSOC>=P.battery.SOCmin-1e-9 && R.MaximumSOC<=P.battery.SOCmax+1e-9 && ...
    R.PeakAxleLimitExcess_N<=1 && R.PeakFrontFloorShortfall_N<=1 && R.PeakUnmetBrakeForce_N<=1 && ...
    R.PeakBrakeSplitResidual_N<1e-6 && R.PeakNegativeFrictionForce_N<1e-8;
end

function y=max0(x)
y=max([0;x(:)]);
end
