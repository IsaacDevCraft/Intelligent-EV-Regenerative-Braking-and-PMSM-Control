function FOC_PlotProtection(baseline,traces,outDir)
%FOC_PLOTPROTECTION Compare cold start, recovery and enabled fault cases.
if nargin<3 || isempty(outDir), outDir=fullfile(setup_phase2(),'results_protection'); end
B=baseline{1}; T=traces{1}; R=traces{4}; C=traces{5}; O=traces{6}; J=traces{7};
f=figure('Visible','off','Color','white','Position',[48 48 1060 740]);
cleanup=onCleanup(@()close(f)); %#ok<NASGU>
tiledlayout(f,2,2,'TileSpacing','compact','Padding','compact');
nexttile;
plot(B.Time_s*1e3,B.TorqueRequest_Nm,'k--',B.Time_s*1e3,B.Torque_Nm, ...
    T.Time_s*1e3,T.MeanTorque_Nm,'LineWidth',1.3);
legend('Requested','Original forced connection','Protected isolation','Location','best');
title('Same 9,000 rpm request at 350 V'); ylabel('Torque (N·m)'); grid on;
nexttile;
plot(B.Time_s*1e3,B.ActualPhasePeak_A,T.Time_s*1e3,T.CurrentPeakPhase_A,'LineWidth',1.3);
hold on; yline(T.PhaseTrip_A(1),'k--','Phase trip');
title('Measured phase peak'); ylabel('Current (A)'); grid on;
legend('Original forced connection','Protected isolation','Location','best');
nexttile;
plot(B.Time_s*1e3,B.PreLimitDemand_V,B.Time_s*1e3,B.AppliedVoltage_V, ...
    T.Time_s*1e3,T.VoltageCommand_V,'LineWidth',1.3); hold on;
yline(B.PhysicalVoltageLimit_V(1),'k--','Physical SVPWM limit');
yline(T.BackEMF_V(1),'k:','Back EMF'); ylim([0,max([240;B.PreLimitDemand_V])*1.06]); grid on;
xlabel('Time (ms)'); ylabel('Phase-peak voltage (V)'); title('Voltage saturation and gate inhibit');
legend('Original demand','Original applied','Protected command','Location','best');
nexttile;
plot(B.Time_s*1e3,B.IdIntegral_V,B.Time_s*1e3,B.IqIntegral_V, ...
    T.Time_s*1e3,T.IqIntegralEnd_V,'LineWidth',1.3);
legend('Original d PI','Original q PI','Protected PI','Location','best');
title('PI voltage states'); xlabel('Time (ms)'); ylabel('Voltage (V)'); grid on;
export_pair(f,outDir,'Cold_Start_Before_After');

clf(f); tiledlayout(f,2,2,'TileSpacing','compact','Padding','compact');
nexttile; yyaxis left; plot(R.Time_s,R.ShaftSpeed_rpm,'LineWidth',1.35); ylabel('Speed (rpm)');
yyaxis right; stairs(R.Time_s,R.Mode,'LineWidth',1.15); ylabel('Controller mode');
title('Isolated speed reduction and reconnection'); grid on;
nexttile; plot(R.Time_s,R.IdEnd_A,R.Time_s,R.IqEnd_A,'LineWidth',1.25);
legend('Measured d','Measured q','Location','best'); ylabel('Peak-convention current (A)');
title('Field current develops during the speed ramp'); grid on;
nexttile; plot(R.Time_s,R.TorqueCmd_Nm,'k--',R.Time_s,R.MeanTorque_Nm,'LineWidth',1.3);
title('Traction, regeneration, and charge rejection'); ylabel('Torque (N·m)');
xlabel('Time (s)'); grid on; legend('Request','Measured','Location','best');
nexttile; plot(R.Time_s,R.CurrentPeakPhase_A,R.Time_s,R.RefCurrent_A,'LineWidth',1.2); hold on;
yline(R.PhaseTrip_A(1),'k--','Phase trip'); yline(R.ReferenceCeiling_A(1),'k:','d–q reference ceiling');
title('Separate phase and reference current limits'); ylabel('Current (A)'); xlabel('Time (s)'); grid on;
legend('Measured phase peak','d–q reference norm','Location','best');
export_pair(f,outDir,'High_Speed_Recovery');

clf(f); tiledlayout(f,2,2,'TileSpacing','compact','Padding','compact');
nexttile; plot(C.Time_s,C.BusEnd_V,O.Time_s,O.BusEnd_V,'LineWidth',1.3); hold on;
yline(C.OvervoltageTrip_V(1),'k--','Trip threshold'); xline(.1,'k:','Charger rejection');
legend('Chopper available','Chopper failed','Location','best');
ylabel('DC link (V)'); title('Charge rejection with healthy and failed chopper'); grid on;
nexttile; plot(C.Time_s,-C.InverterDC_W/1000,C.Time_s,C.ChargerAccepted_W/1000, ...
    C.Time_s,C.Chopper_W/1000,'LineWidth',1.2); xline(.1,'k:'); grid on;
legend('Inverter export','Charger intake','Chopper','Location','best');
ylabel('Power (kW)'); title('Where the residual regeneration energy goes');
nexttile; stairs(O.Time_s,O.Mode,'LineWidth',1.3); hold on;
stairs(O.Time_s,O.FaultCode,'--','LineWidth',1.2);
legend('Mode','Fault code','Location','best'); ylabel('State code'); xlabel('Time (s)');
title('Overvoltage latch and controlled isolation'); grid on;
nexttile; plot(J.Time_s,J.CurrentPeakPhase_A,'LineWidth',1.25); hold on;
yline(J.PhaseTrip_A(1),'k--','Injected trip');
yyaxis right; stairs(J.Time_s,J.FaultCode,'LineWidth',1.1);
ylabel('Fault code'); yyaxis left; ylabel('Measured phase peak (A)');
xlabel('Time (s)'); title('Phase overcurrent latch and manual reset'); grid on;
export_pair(f,outDir,'Charge_Rejection_and_Faults');
end

function export_pair(f,outDir,name)
exportgraphics(f,fullfile(outDir,[name '.png']),'Resolution',300);
exportgraphics(f,fullfile(outDir,[name '.pdf']),'ContentType','vector');
end
