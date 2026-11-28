function [checks,summary]=FOC_ValidateBench(outDir)
%FOC_VALIDATEBENCH Run the physical, control and published-point checks.
setup_phase2;
if nargin<1 || isempty(outDir)
    outDir=fullfile(fileparts(fileparts(mfilename('fullpath'))),'results');
end
if ~isfolder(outDir), mkdir(outDir); end
P=FOC_Parameters();
P350=FOC_Parameters(350,10000);
time=[0;.05;.10;.15];
step=[time,[60;-60;0;0],1000*ones(4,1)];
high=[0 100 9000;.05 -100 9000;.10 -100 9000];
cap=[0 -60 3000 4000;.10 -60 3000 4000];
blocked=[0 -60 3000 0;.10 -60 3000 0];
rotor=[0 40 1000 Inf 20;.06 40 1000 Inf 20];
[highZeroId,highZeroIq]=FOC_CurrentReference(0,9000*2*pi/60,P350.Vdc,P350);
highInitial=[highZeroId;highZeroIq];
names=["Step_Averaged";"Step_Switching";"FieldWeakening_Averaged"; ...
    "FieldWeakening_Switching";"ChargeCap_Averaged";"ChargeBlock_Averaged"; ...
    "Rotor_Averaged";"Step_SwitchingRefined";"FieldWeakening_Cold_Averaged"; ...
    "ChargeCap_Switching"];
modes=["averaged";"switching";"averaged";"switching";"averaged";"averaged"; ...
    "averaged";"switching";"averaged";"switching"];
refined=P;
refined.nSwitchSubsteps=2*P.nSwitchSubsteps;
fixtures={step;step;high;high;cap;blocked;rotor;step;high;cap};
parameters={P;P;P350;P350;P;P;P;refined;P350;P};
initials={[];[];highInitial;highInitial;[];[];[];[];[];[]};
traces=cell(size(names));
summaryData=zeros(numel(names),12);
checks=table('Size',[0 5], ...
    'VariableTypes',{'string','double','double','logical','string'}, ...
    'VariableNames',{'Check','Observed','UpperLimit','Pass','Units'});
for k=1:numel(names)
    Q=parameters{k};
    initial=initials{k};
    if isempty(initial), initial=[0;0]; end
    T=FOC_RunBench(fixtures{k},Q,modes(k),initial);
    traces{k}=T;
    writetable(T,fullfile(outDir,names(k)+".csv"));
    x=T(T.Interval==1,:);
    discharge=sum(max(x.DC_W,0))*Q.Ts;
    charge=sum(max(-x.DC_W,0))*Q.Ts;
    copper=sum(x.Copper_W)*Q.Ts;
    throughput=max(discharge+charge,1);
    energyResidual=sum(abs(x.ElectricalResidual_J))/throughput;
    dcResidual=sum(abs(x.DCPortResidual_J))/throughput;
    mechanicalResidual=sum(abs(x.MechanicalResidual_J))/throughput;
    chargePower=max(max(-x.DC_W),0);
    mot=x.DC_W>0 & x.Electromagnetic_W>0 & abs(x.Command_Nm)>0;
    regen=x.DC_W<0 & x.Electromagnetic_W<0 & abs(x.Command_Nm)>0;
    % Per-quadrant settled efficiencies appear below. These sums retain
    % transition energy and are for energy reconciliation only.
    summaryData(k,:)=[discharge charge copper sum(x.MagneticChange_J) ...
        sum(x.ShaftWork_J) sum(x.DampingLoss_J) sum(x.KineticChange_J) ...
        chargePower sum(x.Electromagnetic_W(mot))*Q.Ts ...
        -sum(x.Electromagnetic_W(regen))*Q.Ts,max(x.CurrentPeak_A), ...
        max([0;x.CurrentPeak_A-Q.Imax])];
    checks=addcheck(checks,names(k)+" electrical residual",energyResidual,1e-8,"fraction");
    checks=addcheck(checks,names(k)+" inverter residual",dcResidual,1e-8,"fraction");
    checks=addcheck(checks,names(k)+" mechanical residual",mechanicalResidual,1e-8,"fraction");
    total=x.DC_W*Q.Ts-x.Copper_W*Q.Ts-x.MagneticChange_J ...
        -x.ShaftWork_J-x.DampingLoss_J-x.KineticChange_J;
    checks=addcheck(checks,names(k)+" whole-system residual", ...
        sum(abs(total))/throughput,1e-8,"fraction");
    checks=addcheck(checks,names(k)+" current reference excess", ...
        max([0;x.CurrentReference_A-Q.Imax]),1e-6,"A peak");
    checks=addcheck(checks,names(k)+" duty excess", ...
        max([0;max(x{:,29:31},[],2)-1;-min(x{:,29:31},[],2)]),1e-12,"fraction");
    checks=addcheck(checks,names(k)+" requested voltage excess", ...
        max([0;x.VoltageCommand_V-Q.Vdc/sqrt(3)]),1e-9,"V peak");
    fprintf('Executed %s (%d controller intervals).\n',names(k),height(x));
end
summary=array2table(summaryData,'VariableNames',{'DCDischarge_J','DCCharge_J', ...
    'CopperLoss_J','MagneticChange_J','ShaftWork_J','DampingLoss_J','KineticChange_J', ...
    'PeakPeriodCharge_W','QuadrantMotoringEM_J','QuadrantRegenerationEM_J', ...
    'ObservedPeakCurrent_A','ObservedPeakAboveReferenceCeiling_A'});
summary=addvars(summary,names,modes,'Before',1,'NewVariableNames',{'Case','Inverter'});

windowRows=cell(0,1);
for k=[1:4 9]
    X=traces{k};
    Q=parameters{k};
    for j=1:2
        direction=3-2*j;
        range=[.035 .05]+(j-1)*.05;
        x=X(X.Time_s>=range(1) & X.Time_s<range(2),:);
        torqueError=abs(mean(x.MeanTorque_Nm-x.Reference_Nm));
        currents=[mean(x.IdMean_A-x.IdReference_A),mean(x.IqMean_A-x.IqReference_A)];
        checks=addcheck(checks,names(k)+" direction "+direction+" mean torque error", ...
            torqueError,0.05*abs(mean(x.Reference_Nm)),"Nm");
        checks=addcheck(checks,names(k)+" direction "+direction+" mean dq error", ...
            norm(currents),0.05*mean(x.CurrentReference_A),"A peak");
        shaft=mean(x.ShaftWork_J)/Q.Ts;
        dc=mean(x.DC_W);
        directionValid=sign(dc)==direction && sign(shaft)==direction;
        efficiency=NaN;
        if directionValid
            if direction>0, efficiency=shaft/dc; else, efficiency=dc/shaft; end
            checks=addcheck(checks,names(k)+" direction "+direction+" efficiency outside [0,1]", ...
                max([0;-efficiency;efficiency-1]),1e-6,"fraction");
        end
        checks=addcheck(checks,names(k)+" direction "+direction+" shaft or DC sign error", ...
            double(~directionValid),0,"flag");
        windowRows{end+1,1}={names(k),direction,mean(x.Command_Nm),mean(x.Reference_Nm), ...
            mean(x.MeanTorque_Nm),norm(currents),mean(x.DC_W),efficiency,max(x.CurrentPeak_A)}; %#ok<AGROW>
    end
end
windows=cell2table(vertcat(windowRows{:}),'VariableNames',{'Case','Direction', ...
    'Requested_Nm','FeasibleReference_Nm','Achieved_Nm','MeanDQTrackingError_A', ...
    'MeanDC_W','ShaftToDCOrDCToShaftEfficiency','PeakObservedCurrent_A'});
checks=addcheck(checks,"Charge cap period excess",max(0,summary.PeakPeriodCharge_W(5)-4000),1e-6,"W");
checks=addcheck(checks,"Charge cap switching period excess",max(0,summary.PeakPeriodCharge_W(10)-4000),1e-6,"W");
checks=addcheck(checks,"Charge block period excess",summary.PeakPeriodCharge_W(6),1e-6,"W");
checks=addcheck(checks,"Charge cap activates command limit", ...
    double(all(traces{5}.Permitted_Nm==traces{5}.Command_Nm)),0,"flag");
checks=addcheck(checks,"Free rotor accelerates under positive net torque", ...
    double(traces{7}.Omega_rad_s(end)<=traces{7}.Omega_rad_s(1)),0,"flag");
checks=addcheck(checks,"350 V high-speed reference derates command", ...
    double(all(abs(traces{3}.Reference_Nm)>=abs(traces{3}.Command_Nm)-1e-6)),0,"flag");
checks=addcheck(checks,"Averaged and switching nominal mean torque delta", ...
    max(abs(windows.Achieved_Nm(1:2)-windows.Achieved_Nm(3:4))),1.5,"Nm");
checks=addcheck(checks,"Switching refinement total DC energy delta", ...
    max(abs(summaryData(2,1:2)-summaryData(8,1:2))./max(summaryData(8,1:2),1)), ...
    0.01,"fraction");

[doe,checks]=published_points(checks);
writetable(checks,fullfile(outDir,'Bench_Checks.csv'));
writetable(summary,fullfile(outDir,'Energy_Summary.csv'));
writetable(windows,fullfile(outDir,'Steady_Tracking.csv'));
writetable(doe,fullfile(outDir,'DOE_Measured_Comparison.csv'));
save(fullfile(outDir,'Bench_Results.mat'),'P','P350','names','traces','summary', ...
    'windows','checks','doe','fixtures','parameters','initials');
make_plots(traces,doe,outDir,P);
fprintf('Bench validation: %d/%d checks pass.\n',nnz(checks.Pass),height(checks));
disp(checks(~checks.Pass,:));
end

function T=addcheck(T,name,observed,limit,unit)
T(end+1,:)={name,observed,limit,isfinite(observed)&&observed<=limit,unit};
end

function [T,checks]=published_points(checks)
% DOE Table I.6-2, printed page 41. Measured current convention is retained
% as source-labelled line amperes. The model column is derived phase RMS.
P=FOC_Parameters(350,5000);
rpm=1000;
w=rpm*2*pi/60;
loadTorque=[10;20;40;60];
publishedCalcPower=[1167;2228;4389;6563];
measuredPower=[1127.24;2199.84;4401.46;6624.93];
publishedCalcCurrent=[22.69;42.07;76.23;105.36];
measuredCurrent=[22.92;41.86;76.12;105.69];
modelPower=zeros(4,1);
modelCurrent=modelPower;
for k=1:4
    torque=loadTorque(k)+P.B*w;
    X=FOC_RunBench([0 torque rpm;.20 torque rpm],P,'switching');
    % Use the last full mechanical revolution, after startup. For a
    % balanced floating neutral, the aggregate RMS also follows dq norm.
    q=X(X.Time_s>=.14 & X.Interval==1,:);
    modelPower(k)=mean(q.AC_W);
    meanPeakCurrentSquared=mean(q.Copper_W)/(1.5*P.Rs);
    modelCurrent(k)=sqrt(meanPeakCurrentSquared/2);
end
powerDeltaPct=100*(modelPower-measuredPower)./measuredPower;
checks=addcheck(checks,"DOE measured inverter output power max relative error", ...
    max(abs(powerDeltaPct)),5,"percent");
T=table(loadTorque,repmat(rpm,4,1),publishedCalcPower,measuredPower,modelPower, ...
    powerDeltaPct,publishedCalcCurrent,measuredCurrent,modelCurrent, ...
    'VariableNames',{'ShaftLoad_Nm','Speed_rpm','DOECalculatedAC_W','DOEMeasuredAC_W', ...
    'ModelAC_W','ModelVsMeasuredAC_pct','DOECalculatedLine_A','DOEMeasuredLine_A','ModelPhaseRMS_A'});
end

function make_plots(trace,doe,outDir,P)
f=figure('Visible','off','Color','white','Position',[50 50 1050 740]);
cleanup=onCleanup(@()close(f)); %#ok<NASGU>
tiledlayout(f,2,2,'TileSpacing','compact','Padding','compact');
a=trace{1}; s=trace{2}; h=trace{4}; c=trace{5};
nexttile; plot(a.Time_s*1e3,a.Command_Nm,'k--',a.Time_s*1e3,a.MeanTorque_Nm, ...
    s.Time_s*1e3,s.MeanTorque_Nm,'LineWidth',1.2); grid on
xlabel('Time (ms)'); ylabel('Torque (N m)'); title('Torque reversal at 1000 rpm');
legend('Request','Averaged','Switching','Location','best');
nexttile; plot(s.Time_s*1e3,s.IdReference_A,'--',s.Time_s*1e3,s.IdMean_A, ...
    s.Time_s*1e3,s.IqReference_A,'--',s.Time_s*1e3,s.IqMean_A,'LineWidth',1.2); grid on
xlabel('Time (ms)'); ylabel('Peak-current convention (A)'); title('Switching inverter current tracking');
legend('d reference','d mean','q reference','q mean','Location','best');
nexttile; plot(h.Time_s*1e3,h.Command_Nm,'k--',h.Time_s*1e3,h.Reference_Nm, ...
    h.Time_s*1e3,h.MeanTorque_Nm,'LineWidth',1.2); grid on
xlabel('Time (ms)'); ylabel('Torque (N m)'); title('Field weakening at 9000 rpm, 350 V');
legend('Request','Feasible reference','Switching','Location','best');
nexttile; plot(c.Time_s*1e3,-c.DC_W/1e3,'LineWidth',1.2); hold on; yline(4,'k--'); grid on
xlabel('Time (ms)'); ylabel('DC charge power (kW)'); title('Charge-power cap at 3000 rpm');
legend('Period-mean charge power','4 kW limit','Location','best');
exportgraphics(f,fullfile(outDir,'FOC_Tracking.png'),'Resolution',300);
exportgraphics(f,fullfile(outDir,'FOC_Tracking.pdf'),'ContentType','vector');

f2=figure('Visible','off','Color','white','Position',[50 50 1050 405]);
cleanup2=onCleanup(@()close(f2)); %#ok<NASGU>
tiledlayout(f2,1,2,'TileSpacing','compact','Padding','compact');
nexttile; plot(s.Time_s*1e3,cumsum(s.DC_W.*s.Interval)*P.Ts, ...
    s.Time_s*1e3,cumsum(s.ShaftWork_J.*s.Interval), ...
    s.Time_s*1e3,cumsum(s.Copper_W.*s.Interval)*P.Ts,'LineWidth',1.3); grid on
xlabel('Time (ms)'); ylabel('Signed energy (J)'); title('Energy during motoring and regeneration');
legend('DC input','Shaft output','Copper loss','Location','best');
nexttile; plot(doe.ShaftLoad_Nm,doe.DOEMeasuredAC_W/1e3,'ko', ...
    doe.ShaftLoad_Nm,doe.ModelAC_W/1e3,'s--','LineWidth',1.2); grid on
xlabel('Shaft load (N m)'); ylabel('Inverter AC output (kW)');
title('DOE measurement comparison at 1000 rpm'); legend('DOE measured','Model','Location','best');
exportgraphics(f2,fullfile(outDir,'FOC_Energy_and_DOE.png'),'Resolution',300);
exportgraphics(f2,fullfile(outDir,'FOC_Energy_and_DOE.pdf'),'ContentType','vector');
end
