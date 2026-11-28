function [R,cases,traces]=FOC_ValidateProtection(outDir)
%FOC_VALIDATEPROTECTION Execute and audit the isolated-start protection suite.
root=setup_phase2();
if nargin<1 || isempty(outDir), outDir=fullfile(root,'results_protection'); end
if ~isfolder(outDir), mkdir(outDir); end
P=FOC_Parameters(350,10000);
Q=FOC_ProtectionParameters(P);
physics=FOC_StartupFeasibility(P,[7000;9000]);
writetable(physics,fullfile(outDir,'Startup_Feasibility.csv'));
cases=FOC_ProtectionCases(P,Q);
traces=cell(numel(cases),1);
checks=table('Size',[0 5],'VariableTypes',{'string','string','double','double','logical'}, ...
    'VariableNames',{'Case','Check','Observed','Maximum','Pass'});
checks=flag(checks,"Analytical","7000 rpm within startup reserve",physics.ZeroCurrentPlanningFeasible(1));
checks=flag(checks,"Analytical","9000 rpm outside linear limit with diode risk", ...
    ~physics.ZeroCurrentLinearFeasible(2)&&physics.PassiveDiodeConductionPossible(2));
metrics=zeros(numel(cases),12);
dashboardCases=repmat(struct('Name',"",'Trace',table(),'Limits',struct()),numel(cases),1);
for k=1:numel(cases)
    C=cases(k);
    name=C.Name;
    q=C.Q;
    T=FOC_ProtectedBench(C.Profile,C.P,q,C.Variant);
    writetable(T,fullfile(outDir,name+".csv"));
    traces{k}=T;
    dashboardCases(k)=struct('Name',name,'Trace',T,'Limits',struct( ...
        'ReferenceCurrentLimit_A',P.Imax,'PhaseCurrentTrip_A',q.PhaseTrip_A, ...
        'BusOvervoltageTrip_V',q.OvervoltageTrip_V,'ChopperOn_V',q.ChopperOn_V, ...
        'ChopperOff_V',q.ChopperOff_V));
    firstTrip=find(T.TripEntered,1);
    firstClose=find(T.ContactorClosed,1);
    firstOpen=find(T.ContactorOpened,1);
    values=[NaN NaN NaN NaN];
    if ~isempty(firstTrip), values(1:2)=[T.Time_s(firstTrip),T.FaultCode(firstTrip)]; end
    if ~isempty(firstClose), values(3)=T.Time_s(firstClose); end
    if ~isempty(firstOpen), values(4)=T.Time_s(firstOpen); end
    scale=max(1,P.Ts*sum(abs(T.InverterDC_W)+T.SourceFeed_W+T.ChargerAccepted_W+T.Chopper_W));
    netError=sum(abs(T.SystemBalanceResidual_J))/scale;
    metrics(k,:)=[height(T),max(T.CurrentPeakPhase_A),max(T.CurrentPeakDQ_A), ...
        max(T.RefCurrent_A),max(T.BusEnd_V),sum(T.ChargerAccepted_W)*P.Ts, ...
        sum(T.Chopper_W)*P.Ts,values,netError];
    checks=bound(checks,name,"Reference dq ceiling excess (A)",max([0;T.RefCurrent_A-P.Imax]),1e-6);
    checks=bound(checks,name,"Charger cap excess (W)",max([0;T.ChargerAccepted_W-T.ChargerCap_W]),1e-6);
    checks=bound(checks,name,"Charger accepts while disabled (W)",max([0;T.ChargerAccepted_W(~T.ChargerEnabled)]),1e-9);
    checks=bound(checks,name,"DC-link relative residual",sum(abs(T.LinkBalanceResidual_J))/scale,1e-8);
    checks=bound(checks,name,"Inverter relative residual",sum(abs(T.InverterBalanceResidual_J))/scale,1e-8);
    checks=bound(checks,name,"Electrical relative residual",sum(abs(T.ElectricalBalanceResidual_J))/scale,1e-8);
    checks=bound(checks,name,"Combined relative energy residual",netError,1e-8);
    checks=bound(checks,name,"Opening current above clearance (A)", ...
        max([0;T.CurrentPhaseAtEnd_A(T.ContactorOpened)-q.OpenCurrent_A]),1e-9);
    checks=bound(checks,name,"Phase current while physically isolated (A)", ...
        max([0;T.CurrentPeakPhase_A(~T.Connected)]),1e-9);
    checks=bound(checks,name,"Requests passed through a latched fault (Nm)", ...
        max([0;abs(T.PermittedTorque_Nm(ismember(T.ModeStart,[3 4])))]),1e-9);
    released=T.FaultLatched(1:end-1) & ~T.FaultLatched(2:end);
    checks=flag(checks,name,"Fault release requires an accepted reset",all(~released | T.ResetAccepted(2:end)));
    fprintf('Protected %s: %d intervals, %.3f A phase peak, %.3f V DC peak, first fault %.0f.\n', ...
        name,height(T),metrics(k,2),metrics(k,5),values(2));
end
for k=1:2
    T=traces{k}; name=cases(k).Name;
    checks=flag(checks,name,"9000 rpm command rejected for the entire original-duration case", ...
        all(T.SyncRejected & ~T.Connected & ~T.ContactorClosed));
    checks=bound(checks,name,"Torque delivered while startup is rejected (Nm)",max(abs(T.MeanTorque_Nm)),1e-9);
    checks=bound(checks,name,"PI state while isolated (V)", ...
        max(abs([T.IdIntegralEnd_V;T.IqIntegralEnd_V])),1e-9);
end
for k=3:4
    T=traces{k}; name=cases(k).Name;
    z=T.ContactorClosed;
    warm=T.Time_s>=.44 & T.Time_s<.455;
    pos=T.Time_s>=.500 & T.Time_s<.520;
    neg=T.Time_s>=.565 & T.Time_s<.590;
    checks=flag(checks,name,"Unsafe reset rejected and one safe reconnection after speed reduction", ...
        ~any(T.ResetAccepted(T.Time_s<.025)) && nnz(z)==1 && ...
        all(T.Time_s(z)>=.15999 & T.ShaftSpeed_rpm(z)==7000));
    checks=bound(checks,name,"Current on reconnection before PWM is applied (A)", ...
        max([0;hypot(T.IdStart_A(z),T.IqStart_A(z))]),1e-9);
    checks=bound(checks,name,"Bumpless PI initializer error (V)", ...
        max([0;abs(T.IdIntegralStart_V(z)-P.Rs*T.IdStart_A(z)); ...
        abs(T.IqIntegralStart_V(z)-P.Rs*T.IqStart_A(z))]),1e-9);
    checks=flag(checks,name,"Actual winding current establishes field weakening during speed ramp", ...
        mean(T.IdMean_A(warm))<-40 && abs(mean(T.IqMean_A(warm)))<10);
    checks=bound(checks,name,"Recovered 9000 rpm motoring steady torque error (Nm)", ...
        abs(mean(T.MeanTorque_Nm(pos))-40),2);
    checks=bound(checks,name,"Recovered 9000 rpm regen steady torque error (Nm)", ...
        abs(mean(T.MeanTorque_Nm(neg))+40),2);
    checks=flag(checks,name,"Reversal draws then returns DC power", ...
        mean(T.InverterDC_W(pos))>0 && mean(T.InverterDC_W(neg))<0);
    checks=flag(checks,name,"Recovery stays below phase and DC fault comparators", ...
        ~any(T.FaultLatched));
    checks=bound(checks,name,"9000 rpm zero charge request settled torque magnitude (Nm)", ...
        abs(mean(T.MeanTorque_Nm(T.Time_s>=.63))),2);
end
T=traces{5}; C=cases(5); after=T.Time_s>=.10;
checks=flag(checks,C.Name,"Charge rejected amid a generating transient", ...
    any(T.ChargerAccepted_W(~after)>1000) && any(T.InverterDC_W(after)<-1000) ...
    && any(T.ChargePolicyLimited(after)));
checks=flag(checks,C.Name,"Chopper dissipates rejected energy and avoids overvoltage latch", ...
    any(T.Chopper_W(after)>0) && max(T.BusEnd_V)<C.Q.OvervoltageTrip_V && ~any(T.FaultLatched));
checks=flag(checks,C.Name,"Chopper switches on then off through hysteresis", ...
    any(diff(double(T.ChopperOn))>0) && any(diff(double(T.ChopperOn))<0));
T=traces{6}; C=cases(6);
trip=find(T.TripEntered & T.FaultCode==2,1);
checks=flag(checks,C.Name,"Failed chopper causes detectable bus overvoltage and a latched fault", ...
    ~isempty(trip) && T.OvervoltageExceeded(trip) && T.Time_s(trip)>=.10);
checks=flag(checks,C.Name,"Overvoltage rundown ends in electrical isolation", ...
    any(T.ContactorOpened) && T.Mode(end)==4 && ~T.ConnectedEnd(end));
checks=flag(checks,C.Name,"Reset is rejected while the bus is above the reset limit", ...
    all(~T.ResetAccepted(T.Time_s>=.14999)) && T.BusStart_V(find(T.Time_s>=.14999,1))>C.Q.ResetMaxBus_V);
T=traces{7}; C=cases(7);
trip=find(T.TripEntered & T.FaultCode==1,1);
checks=flag(checks,C.Name,"Raw phase magnitude trips the injected comparator", ...
    ~isempty(trip) && T.CurrentPeakPhase_A(trip)>=C.Q.PhaseTrip_A && T.PhaseTripExceeded(trip));
checks=flag(checks,C.Name,"First overcurrent trip inhibits torque by next control interval", ...
    ~isempty(trip) && trip<height(T) && T.PermittedTorque_Nm(trip+1)==0);
checks=flag(checks,C.Name,"Overcurrent runs down and isolates before a safe reset", ...
    any(T.ContactorOpened) && any(T.ResetAccepted(T.Time_s>=.17499)) && ...
    ~any(T.ResetAccepted(T.Time_s<.17499)));
checks=flag(checks,C.Name,"Regeneration succeeds after explicit overcurrent reset", ...
    mean(T.MeanTorque_Nm(T.Time_s>=.235))<-18 && ~T.FaultLatched(end));
T=traces{8}; C=cases(8);
trip=find(T.TripEntered & T.FaultCode==1,1);
checks=flag(checks,C.Name,"Default phase comparator catches actual high-speed switching current", ...
    ~isempty(trip) && T.ShaftSpeed_rpm(trip)==9000 && ...
    T.CurrentPeakPhase_A(trip)>=C.Q.PhaseTrip_A && T.RefCurrent_A(trip)<=C.P.Imax+1e-6);
checks=flag(checks,C.Name,"External speed reduction permits latched high-speed fault isolation", ...
    any(T.ContactorOpened) && T.Mode(end)==4 && ~T.ConnectedEnd(end));
overview=array2table(metrics,'VariableNames',{'Intervals','PeakPhase_A','PeakDQ_A','PeakReference_A', ...
    'PeakBus_V','AcceptedCharge_J','ChopperEnergy_J','FirstTripTime_s','FirstFaultCode', ...
    'FirstClose_s','FirstOpen_s','WholeSystemRelativeResidual'});
overview=addvars(overview,string({cases.Name})','Before',1,'NewVariableNames','Case');
writetable(overview,fullfile(outDir,'Protection_Summary.csv'));
writetable(checks,fullfile(outDir,'Protection_Checks.csv'));
R=struct('Checks',checks,'Summary',overview,'Physics',physics);
save(fullfile(outDir,'Protection_Results.mat'),'R','cases','traces','dashboardCases','-v7');
fprintf('Protection validation: %d/%d checks passed.\n',nnz(checks.Pass),height(checks));
disp(checks(~checks.Pass,:));
end

function T=bound(T,c,n,x,L)
T(end+1,:)={c,string(n),double(x),L,isfinite(x)&&x<=L};
end

function T=flag(T,c,n,ok)
T=bound(T,c,n,double(~ok),0);
end
