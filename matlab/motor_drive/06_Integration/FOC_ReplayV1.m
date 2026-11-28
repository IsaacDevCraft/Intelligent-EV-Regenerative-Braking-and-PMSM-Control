function T = FOC_ReplayV1(v1Root,outputDir)
%FOC_REPLAYV1 Evaluate preserved Phase 1 shaft points with a steady-state IPMSM.
% This is an averaged, quasi-steady replay at the original 0.1 s trace
% resolution. The speed and shaft requests are inputs, not FOC outcomes.
% The steady-state electrical solution at each point has did/dt=diq/dt=0.
% No current-loop dynamics, switching or vehicle re-simulation are implied.
% Return direction-specific energy on identical accepted intervals for the
% two models. Keep points that exceed the new study envelope in the audit.
root = fileparts(fileparts(mfilename('fullpath')));
if nargin<1 || isempty(v1Root)
    v1Root = fullfile(fileparts(root),'Intelligent_EV_Regenerative_Braking');
end
if nargin<2 || isempty(outputDir)
    outputDir = fullfile(root,'results','replay');
end
addpath(root,fullfile(root,'02_Control'));
v1Root = char(java.io.File(char(v1Root)).getCanonicalPath());
outputDir = char(java.io.File(char(outputDir)).getCanonicalPath());
if strcmpi(outputDir,v1Root) || startsWith(outputDir,[v1Root filesep],'IgnoreCase',true)
    error('FOC:ReadOnlyV1','Replay outputs must be outside the Phase 1 project.');
end
generated = fullfile(v1Root,'08_Results','generated');
traceDir = fullfile(generated,'cycle_traces');
cycleFiles = ["UDDS.csv","WLTCClass3b.csv","HWFET.csv"];
cycleNames = ["UDDS","WLTC Class 3b","HWFET"];
for file=cycleFiles
    if ~isfile(fullfile(traceDir,file))
        error('FOC:ReplaySourceMissing','Phase 1 trace missing: %s',fullfile(traceDir,file));
    end
end
parameterFile=fullfile(generated,'Simulation_Results.mat');
saved = load(parameterFile,'P');
validateattributes(saved.P.battery.Paux,{'numeric'},{'scalar','real','finite','nonnegative'});
v1AuxiliaryW = saved.P.battery.Paux;
P = FOC_Parameters();
method = "Quasi-steady averaged ideal inverter";
source = struct('traceDirectory',traceDir,'phase1ParameterFile',parameterFile, ...
    'traceIntegration','Left endpoint powers multiplied by actual interval duration; final display row excluded', ...
    'phase1DCBoundary','Gross generator or traction electrical power at pack terminal boundary, excluding auxiliary draw', ...
    'phase2DCBoundary','Ideal inverter port signed power, with winding and viscous losses; no auxiliary draw', ...
    'commonIntervalDefinition','Phase 1 flag-free and Phase 2 accepts unmodified shaft demand; energy includes Phase 1 active motor intervals only', ...
    'doeInputSpan','500 to 9000 rpm and 10 to 100 Nm load magnitude; published grid used positive torque only');

strategies = ["Friction only","Fixed 0.5","Regen first", ...
    "Baseline fuzzy","PSO fuzzy","GWO fuzzy"];
needed = {'Strategy','time_s','motorTorque_Nm','motorSpeed_rpm', ...
    'tractionForce_N','regenForce_N','batteryPower_W','regenPower_W', ...
    'infeasible','eceViolation','motorViolation','currentViolation', ...
    'socViolation','IsTerminalSample'};
flagColumns = {'infeasible','eceViolation','motorViolation','currentViolation','socViolation'};
rows = cell(numel(cycleFiles)*numel(strategies),1);
detail = cell(size(rows));
for c = 1:numel(cycleFiles)
    path = fullfile(traceDir,cycleFiles(c));
    importOptions = detectImportOptions(path,'TextType','string');
    if ~all(ismember(needed,importOptions.VariableNames))
        error('FOC:ReplayTraceSchema','Missing required trace columns in %s.',path);
    end
    importOptions.SelectedVariableNames = needed;
    importOptions = setvartype(importOptions,'Strategy','string');
    importOptions = setvartype(importOptions,needed(2:end),'double');
    raw = readtable(path,importOptions);
    rawLabels = unique(raw.Strategy,'stable');
    labelIds = arrayfun(@strategy_id,rawLabels);
    if numel(labelIds)~=numel(strategies) || ~isequal(sort(labelIds(:)),(1:numel(strategies))')
        error('FOC:ReplayStrategies','Expected six uniquely identifiable strategies in %s.',path);
    end
    tr = cell(1,numel(strategies));
    for j=1:numel(strategies)
        tr{j} = raw(raw.Strategy==rawLabels(labelIds==j),:);
    end
    t = tr{1}.time_s;
    h = diff(t);
    assert(~isempty(h) && t(1)==0 && all(isfinite(t)) && all(h>0), ...
        'FOC:ReplayTime','Invalid interval timestamps in %s.',path);
    n = numel(h);
    shaftTorque = zeros(n,numel(strategies));
    rpm = shaftTorque;
    v1Power = shaftTorque;
    v1Flag = false(size(shaftTorque));
    for j=1:numel(strategies)
        q=tr{j};
        assert(isequal(q.time_s,t) && all(q.IsTerminalSample(1:end-1)==0) && ...
            q.IsTerminalSample(end)==1 && all(isfinite(q{:,needed(2:end)}),'all'), ...
            'FOC:ReplayTraceSchema','Intervals or terminal sample differ for %s on %s.',strategies(j),cycleNames(c));
        q=q(1:n,:);
        drive=q.tractionForce_N>0;
        regen=q.regenForce_N>0;
        assert(~any(drive & regen) && all(q.motorTorque_Nm>=0) && ...
            all(q.motorSpeed_rpm>=0) && ~any(q.motorTorque_Nm>1e-9 & ~(drive | regen)), ...
            'FOC:ReplayTorqueSign','Cannot recover a unique shaft torque sign from %s on %s.',strategies(j),cycleNames(c));
        shaftTorque(:,j)=q.motorTorque_Nm.*(double(drive)-double(regen));
        rpm(:,j)=q.motorSpeed_rpm;
        % V1 uses battery power positive on charge. Motoring input includes
        % auxiliaries, so remove that draw. Stored regenPower_W is already
        % gross generator DC output, measured before auxiliaries.
        v1Power(drive,j)=max(0,-q.batteryPower_W(drive)-v1AuxiliaryW);
        v1Power(regen,j)=-q.regenPower_W(regen);
        v1Flag(:,j)=any(q{:,flagColumns}~=0,2);
    end

    omega=rpm*2*pi/60;
    torqueCmd=shaftTorque+P.B*omega;
    aboveSpeed=abs(omega)>P.omegaMax*(1+1e-12);
    aboveShaftTorque=abs(shaftTorque)>P.Tmax+1e-9;
    aboveElectromagneticTorque=abs(torqueCmd)>P.Tmax+1e-9;
    aboveStudyBounds=aboveSpeed | aboveShaftTorque | aboveElectromagneticTorque;
    withinDOESpan=(abs(rpm)>=500 & ~aboveSpeed & abs(shaftTorque)>=10 & ~aboveShaftTorque);
    requestedMotor=abs(shaftTorque)>1e-9;
    evaluated = find(~aboveStudyBounds);
    [points,~,pointIndex] = unique([torqueCmd(evaluated),omega(evaluated)],'rows');
    % Exact duplicate key reuse does not quantize a torque or speed input.
    [solution,feasible,voltageLimited,currentLimited,fw] = solve_points(points,P);
    pointValues = nan(numel(torqueCmd),size(solution,2));
    pointValues(evaluated,:)=solution(pointIndex,:);
    referenceFeasible=false(size(torqueCmd));
    referenceFeasible(evaluated)=feasible(pointIndex);
    voltageLimitedMatrix = false(size(torqueCmd));
    voltageLimitedMatrix(evaluated)=voltageLimited(pointIndex);
    currentLimitedMatrix = false(size(torqueCmd));
    currentLimitedMatrix(evaluated)=currentLimited(pointIndex);
    fieldWeakening = false(size(torqueCmd));
    fieldWeakening(evaluated)=fw(pointIndex);
    pairFeasible=~v1Flag & referenceFeasible;
    allSixFeasible=all(pairFeasible,2);
    v2Power=reshape(pointValues(:,5),size(torqueCmd));
    peakResidual=reshape(pointValues(:,6),size(torqueCmd));
    for j=1:numel(strategies)
        key=(c-1)*numel(strategies)+j;
        active=requestedMotor(:,j);
        paired=active & pairFeasible(:,j);
        shared=active & allSixFeasible;
        noShaft=~active & pairFeasible(:,j);
        sourceDrive=shaftTorque(:,j)>1e-9;
        sourceRegen=shaftTorque(:,j)<-1e-9;
        v1=v1Power(:,j);
        v2=v2Power(:,j);
        rows{key}=struct('Cycle',cycleNames(c),'Strategy',strategies(j), ...
            'Phase1StrategyLabel',tr{j}.Strategy(1),'SourceTraceCSV',cycleFiles(c), ...
            'Method',method,'Vdc_V',P.Vdc, ...
            'TotalIntervals',n,'MotorActiveIntervals',nnz(active), ...
            'AboveDOESpeedCount',nnz(aboveSpeed(:,j)), ...
            'AboveDOEShaftTorqueCount',nnz(aboveShaftTorque(:,j)), ...
            'AbovePhase2ElectromagneticTorqueCount',nnz(aboveElectromagneticTorque(:,j)), ...
            'OutsideDOEAbsoluteSetpointSpanActiveCount',nnz(active & ~withinDOESpan(:,j)), ...
            'OutsidePhase2EnvelopeCount',nnz(~referenceFeasible(:,j)), ...
            'OutsidePhase2EnvelopeActiveCount',nnz(active & ~referenceFeasible(:,j)), ...
            'ConstraintRejectedAfterSpeedTorqueScreen',nnz(~referenceFeasible(:,j) & ~aboveStudyBounds(:,j)), ...
            'VoltageLimitedReferenceCount',nnz(voltageLimitedMatrix(:,j)), ...
            'CurrentLimitedReferenceCount',nnz(currentLimitedMatrix(:,j)), ...
            'FieldWeakeningAcceptedCount',nnz(referenceFeasible(:,j) & fieldWeakening(:,j)), ...
            'Phase1FlaggedCount',nnz(v1Flag(:,j)), ...
            'ValidCommonIntervals',nnz(pairFeasible(:,j)), ...
            'ValidCommonMotorActiveIntervals',nnz(paired), ...
            'CommonMotoringRequestIntervals',nnz(paired & sourceDrive), ...
            'CommonRegenerationRequestIntervals',nnz(paired & sourceRegen), ...
            'CommonAllStrategiesIntervals',nnz(allSixFeasible), ...
            'CommonAllStrategiesMotorActiveIntervals',nnz(shared), ...
            'Phase1AllTraceMotorDCInput_kWh',energy(v1,h,true(n,1),1), ...
            'Phase1AllTraceMotorDCReturn_kWh',energy(v1,h,true(n,1),-1), ...
            'Phase1PairedMotorDCInput_kWh',energy(v1,h,paired,1), ...
            'Phase2PairedMotorDCInput_kWh',energy(v2,h,paired,1), ...
            'Phase1PairedMotorDCReturn_kWh',energy(v1,h,paired,-1), ...
            'Phase2PairedMotorDCReturn_kWh',energy(v2,h,paired,-1), ...
            'Phase1SharedMotorDCInput_kWh',energy(v1,h,shared,1), ...
            'Phase2SharedMotorDCInput_kWh',energy(v2,h,shared,1), ...
            'Phase1SharedMotorDCReturn_kWh',energy(v1,h,shared,-1), ...
            'Phase2SharedMotorDCReturn_kWh',energy(v2,h,shared,-1), ...
            'Phase2ZeroShaftRequestMotorDCInput_kWh',energy(v2,h,noShaft,1), ...
            'PeakSteadyStatePowerResidual_W',max([0;abs(peakResidual(pairFeasible(:,j),j))]), ...
            'UniqueEvaluatedSpeedTorquePairsForCycle',size(points,1));
        idx=(j-1)*n+(1:n)';
        detail{key}=table(t(1:n),h,rpm(:,j),shaftTorque(:,j),torqueCmd(:,j), ...
            pointValues(idx,1),pointValues(idx,2),pointValues(idx,3),pointValues(idx,4), ...
            v1,v2,peakResidual(:,j),aboveSpeed(:,j),aboveShaftTorque(:,j), ...
            aboveElectromagneticTorque(:,j),withinDOESpan(:,j),voltageLimitedMatrix(:,j), ...
            currentLimitedMatrix(:,j),fieldWeakening(:,j),v1Flag(:,j), ...
            referenceFeasible(:,j),pairFeasible(:,j),paired,allSixFeasible,shared, ...
            'VariableNames',{'Time_s','Interval_s','Phase1MotorSpeed_rpm', ...
            'Phase1SignedShaftTorque_Nm','Phase2ElectromagneticRequest_Nm', ...
            'Id_Apk','Iq_Apk','Vd_Vpk','Vq_Vpk','Phase1MotorDCPower_W','Phase2MotorDCPower_W', ...
            'PowerIdentityResidual_W','AboveDOESpeed','AboveDOEShaftTorque', ...
            'AbovePhase2ElectromagneticTorque','WithinDOEAbsoluteSetpointSpan', ...
            'VoltageLimitedReference','CurrentLimitedReference','FieldWeakening', ...
            'Phase1Flagged','Phase2Feasible','PairFeasible','PairEnergyMask', ...
            'AllSixFeasible','AllSixEnergyMask'});
    end
    fprintf('Replayed %s using six preserved trajectories and %d exact unique speed-torque points.\n', ...
        cycleNames(c),size(points,1));
end
T=struct2table(vertcat(rows{:}));
assert(height(T)==18 && all(T.ValidCommonMotorActiveIntervals>0) && ...
    max(T.PeakSteadyStatePowerResidual_W)<1e-7,'FOC:ReplayAcceptance', ...
    'Expected 18 rows with overlapping motor operation and a closed steady-state power identity.');
if ~isfolder(outputDir), mkdir(outputDir); end
writetable(T,fullfile(outputDir,'V1_Cycle_Replay_Summary.csv'));
save(fullfile(outputDir,'V1_Cycle_Replay_Intervals.mat'),'T','detail','P','source', ...
    'v1AuxiliaryW','method','-v7.3');
end

function id=strategy_id(label)
switch lower(label)
    case {"mechanical only","friction only"}, id=1;
    case {"conventional fixed k=0.5","fixed 0.5"}, id=2;
    case {"conventional regen-first","regen first"}, id=3;
    case {"mamdani fuzzy baseline","baseline"}, id=4;
    case {"pso-optimized fuzzy","pso_optimized"}, id=5;
    case {"gwo-optimized fuzzy","gwo_optimized"}, id=6;
    otherwise, id=NaN;
end
end

function [Y,accepted,voltageLimited,currentLimited,fieldWeakening]=solve_points(points,P)
count=size(points,1);
Y=nan(count,6);
accepted=false(count,1);
voltageLimited=accepted;
currentLimited=accepted;
fieldWeakening=accepted;
for i=1:count
    request=points(i,1);
    omega=points(i,2);
    [id,iq,info]=FOC_CurrentReference(request,omega,P.Vdc,P);
    voltageLimited(i)=info.voltageLimited;
    currentLimited(i)=info.currentLimited;
    fieldWeakening(i)=info.fieldWeakening;
    % Keep only steady-state solutions that deliver the unmodified request.
    % Derated candidates remain outside the paired energy boundary.
    if ~info.referenceFeasible || info.derated || ...
            info.currentRef_A>P.Imax+1e-5 || info.voltageRef_V>info.voltageLimit_V+1e-6
        continue
    end
    w=P.p*omega;
    vd=P.Rs*id-w*P.Lq*iq;
    vq=P.Rs*iq+w*(P.psi+P.Ld*id);
    Te=1.5*P.p*(P.psi+(P.Ld-P.Lq)*id)*iq;
    Pdc=1.5*(vd*id+vq*iq);
    Pcu=1.5*P.Rs*(id^2+iq^2);
    Y(i,:)=[id,iq,vd,vq,Pdc,Pdc-Pcu-Te*omega];
    accepted(i)=true;
end
end

function E=energy(power,h,mask,direction)
E=sum(max(0,direction*power(mask)).*h(mask))/3.6e6;
end
