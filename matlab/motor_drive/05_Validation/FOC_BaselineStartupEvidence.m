function [D,peaks]=FOC_BaselineStartupEvidence(outDir)
%FOC_BASELINESTARTUPEVIDENCE Reconstruct PI and phase peaks in the original trials.
root=setup_phase2();
if nargin<1 || isempty(outDir), outDir=fullfile(root,'results_protection'); end
if ~isfolder(outDir), mkdir(outDir); end
B=load(fullfile(root,'results','Bench_Results.mat'),'names','traces','parameters','initials');
labels=["FieldWeakening_Cold_Averaged";"FieldWeakening_Switching"];
D=cell(2,1);
measure=zeros(2,5);
fields={'Time_s','TorqueRequest_Nm','Torque_Nm','Id_A','Iq_A','ActualPhasePeak_A', ...
    'DQVectorPeak_A','MixedPeak_A','IdIntegral_V','IqIntegral_V','PreLimitDemand_V', ...
    'AppliedVoltage_V','PhysicalVoltageLimit_V','PlanningVoltageLimit_V','Bus_V', ...
    'VoltageLimited','PredictedCurrentInfeasible','ReferenceCurrentLimit_A'};
for j=1:numel(labels)
    index=find(B.names==labels(j),1);
    P=B.parameters{index};
    original=B.traces{index};
    a=original(original.Interval==1,:);
    initial=B.initials{index};
    if isempty(initial), initial=[0;0]; end
    state=[initial(:);0];
    vInt=zeros(2,1);
    cmd=initial(:);
    bias=zeros(2,1);
    data=zeros(height(a),numel(fields));
    errorMax=0;
    for k=1:height(a)
        w=a.Omega_rad_s(k);
        ref=[a.IdReference_A(k);a.IqReference_A(k)];
        cmd=FOC_SlewReference(ref,cmd,P);
        [v,duty,nextInt,info]=FOC_ControllerStep(state(1:2),cmd, ...
            state(3)+0.5*P.p*w*P.Ts,w,P.Vdc,vInt,P,bias);
        if j==1, variant='averaged'; else, variant='switching'; end
        [next,Y]=FOC_PlantStep(state,duty,w,P.Vdc,P,variant);
        mix=max(Y.peakPhaseCurrent_A,norm(next(1:2)));
        data(k,:)=[a.Time_s(k),a.Command_Nm(k),Y.Te,next(1:2)', ...
            Y.peakPhaseCurrent_A,Y.peakDqCurrent_A,mix,vInt', ...
            norm(info.requestedVoltageDQ_V),norm(v),info.voltageLimit_V, ...
            info.planningVoltageLimit_V,P.Vdc,...
            double(info.voltageLimited),double(~info.predictedCurrentFeasible),P.Imax];
        errorMax=max(errorMax,max(abs(next(1:2)-[a.IdEnd_A(k);a.IqEnd_A(k)])));
        assert(abs(mix-a.CurrentPeak_A(k))<1e-8,'FOC:BaselinePeakMismatch', ...
            'Archived current peak was not reproduced.');
        vInt=nextInt;
        bias=FOC_UpdateMeanCurrentBias(bias,state(1:2),next(1:2),[Y.idMean;Y.iqMean],P);
        state=next;
    end
    assert(errorMax<1e-8,'FOC:BaselineReconstruction','Archived dq endpoints were not reproduced.');
    D{j}=array2table(data,'VariableNames',fields);
    measure(j,:)=[max(data(:,6)),max(data(:,7)),max(data(:,8)),P.Imax,errorMax];
    writetable(D{j},fullfile(outDir,"Baseline_PI_"+labels(j)+".csv"));
end
peaks=array2table(measure,'VariableNames',{'PeakPhase_A','PeakDQVector_A','PeakMixedLog_A', ...
    'ReferenceCeiling_A','ReconstructionMaxError_A'});
peaks=addvars(peaks,labels,'Before',1,'NewVariableNames','BaselineCase');
writetable(peaks,fullfile(outDir,'Baseline_Peak_Audit.csv'));
end
