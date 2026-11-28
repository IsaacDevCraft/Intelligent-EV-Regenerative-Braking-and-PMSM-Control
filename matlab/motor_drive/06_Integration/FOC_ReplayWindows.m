function T=FOC_ReplayWindows(outDir)
%FOC_REPLAYWINDOWS Drive the dynamic averaged model from archived windows.
% Requires the full quasi-steady V1 replay. Select the one-second feasible
% window with the most motor shaft braking work for each
% strategy/cycle. Friction only has no regen request, so select by decel.
setup_phase2;
if nargin<1 || isempty(outDir)
    outDir=fullfile(fileparts(fileparts(mfilename('fullpath'))),'results');
end
S=load(fullfile(outDir,'V1_Cycle_Replay_Intervals.mat'),'T','detail','P');
P=FOC_Parameters(S.P.Vdc,S.P.fPWM);
n=height(S.T);
traces=cell(n,1);
profiles=cell(n,1);
metrics=zeros(n,9);
for k=1:n
    d=S.detail{k};
    rpm=d.Phase1MotorSpeed_rpm;
    brakePower=max(0,-d.Phase1SignedShaftTorque_Nm).*rpm*2*pi/60;
    selection=brakePower.*d.Interval_s;
    if all(selection==0)
        selection=max(0,[rpm(1:end-1).^2-rpm(2:end).^2;0]);
    end
    startIndex=0;
    score=-Inf;
    t=d.Time_s;
    for j=1:height(d)-1
        ending=j+round(1/d.Interval_s(j));
        if ending>height(d) || abs(t(ending)-t(j)-1)>1e-6, continue; end
        rows=j:ending-1;
        if ~all(d.PairFeasible(rows)), continue; end
        % The bench uses a succession of held dynamometer speeds. Avoid
        % windows with an unusually abrupt imposed speed change.
        if any(abs(diff(rpm(j:ending)))>200), continue; end
        quality=sum(selection(rows));
        if quality>score, score=quality; startIndex=j; stopIndex=ending; end
    end
    assert(startIndex>0,'FOC:NoTraceWindow','No valid one-second archive window for row %d.',k);
    ii=startIndex:stopIndex;
    window=[t(ii)-t(startIndex),d.Phase2ElectromagneticRequest_Nm(ii),rpm(ii)];
    initial=[d.Id_Apk(startIndex);d.Iq_Apk(startIndex)];
    x=FOC_RunBench(window,P,'averaged',initial);
    traces{k}=x;
    profiles{k}=window;
    a=x(x.Interval==1,:);
    afterHold=mod(round(a.Time_s/P.Ts),round(.1/P.Ts))*P.Ts>=.02;
    settled=a(afterHold,:);
    nerr=sqrt(mean((settled.MeanTorque_Nm-settled.Reference_Nm).^2));
    dcCharge=sum(max(-a.DC_W,0))*P.Ts;
    dcDraw=sum(max(a.DC_W,0))*P.Ts;
    residual=sum(abs(a.ElectricalResidual_J))/max(dcDraw+dcCharge,1);
    metrics(k,:)=[t(startIndex),t(stopIndex),min(window(:,2)),max(window(:,2)), ...
        nerr,dcDraw,dcCharge,max(a.CurrentPeak_A),residual];
end
T=array2table(metrics,'VariableNames',{'StartOnV1Cycle_s','StopOnV1Cycle_s', ...
    'MinEMRequest_Nm','MaxEMRequest_Nm','SettledTorqueRMSE_Nm','DCDraw_J', ...
    'DCReturn_J','PeakObservedCurrent_A','RelativeElectricalResidual'});
T=[S.T(:,{'Cycle','Strategy'}),T];
writetable(T,fullfile(outDir,'V1_Dynamic_Window_Summary.csv'));
save(fullfile(outDir,'V1_Dynamic_Windows.mat'),'T','traces','profiles','P','-v7.3');
fprintf('Dynamically replayed %d one-second averaged-inverter windows from V1.\n',height(T));
end
