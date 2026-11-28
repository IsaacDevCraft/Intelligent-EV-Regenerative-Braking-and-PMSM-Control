function S=FOC_ExportWaveform(outDir)
%FOC_EXPORTWAVEFORM Reconstruct three recorded PWM periods for inspection.
setup_phase2;
if nargin<1 || isempty(outDir)
    outDir=fullfile(fileparts(fileparts(mfilename('fullpath'))),'results');
end
D=load(fullfile(outDir,'Bench_Results.mat'),'traces','P');
P=D.P;
P.captureWaveform=true;
T=D.traces{2}; % Nominal switched torque reversal.
k=find(T.Time_s>=.075,1);
t0=T.Time_s(k);
boundary=cell(3,1);
midpoint=cell(3,1);
err=zeros(3,1);
for n=1:3
    j=k+n-1;
    w=T.Omega_rad_s(j);
    state=[T.IdEnd_A(j-1);T.IqEnd_A(j-1);T.RotorAngle_rad(j)];
    [next,L]=FOC_PlantStep(state,T{j,{'DutyA','DutyB','DutyC'}}',w,P.Vdc,P,'switching');
    a=L.waveform;
    off=T.Time_s(j)-t0;
    boundary{n}=array2table([off+a.time_s,a.phaseCurrent_A,a.dqCurrent_A,a.torque_Nm], ...
        'VariableNames',{'Time_s','PhaseA_A','PhaseB_A','PhaseC_A','Id_A','Iq_A','Torque_Nm'});
    midpoint{n}=array2table([off+a.midTime_s,a.phaseVoltage_V,a.poleFraction,a.dcCurrent_A], ...
        'VariableNames',{'Time_s','PhaseA_V','PhaseB_V','PhaseC_V','GateA','GateB','GateC','DCCurrent_A'});
    err(n)=max(abs(next(1:2)-[T.IdEnd_A(j);T.IqEnd_A(j)]));
end
B=vertcat(boundary{:}); M=vertcat(midpoint{:});
assert(max(err)<1e-10,'FOC:WaveformMismatch','Reconstructed current differs from the original PWM trace.');
S=struct('WaveformStart_s',t0,'MaximumReconstructionError_A',max(err), ...
    'MaximumInstantaneousDCReturn_A',max(-M.DCCurrent_A), ...
    'MeanThreePeriodDCReturn_A',-mean(T.DC_W(k:k+2))/P.Vdc);
writetable(B,fullfile(outDir,'PWM_Boundaries.csv'));
writetable(M,fullfile(outDir,'PWM_Midpoints.csv'));
save(fullfile(outDir,'PWM_Waveform.mat'),'B','M','S');
f=figure('Visible','off','Color','white','Position',[100 100 930 680]);
cleanup=onCleanup(@()close(f)); %#ok<NASGU>
tiledlayout(f,3,1,'TileSpacing','compact','Padding','compact');
n=nexttile; stairs(M.Time_s*1e6,M{:,{'GateA','GateB','GateC'}},'LineWidth',1.1);
grid on; ylabel('Upper gate'); yticks([0 1]); title('Center-aligned PWM in regeneration, 400 V and 10 kHz');
legend('A','B','C','Location','best');
n(2)=nexttile; plot(B.Time_s*1e6,B{:,{'PhaseA_A','PhaseB_A','PhaseC_A'}},'LineWidth',1.1); grid on
ylabel('Phase current (A)');
n(3)=nexttile; stairs(M.Time_s*1e6,M.DCCurrent_A,'LineWidth',1.1);
grid on; xlabel('Time from first carrier boundary (µs)'); ylabel('DC current (A)');
yline(-S.MeanThreePeriodDCReturn_A,'k--','Mean current');
linkaxes(n,'x');
exportgraphics(f,fullfile(outDir,'FOC_PWM_Transient.png'),'Resolution',300);
exportgraphics(f,fullfile(outDir,'FOC_PWM_Transient.pdf'),'ContentType','vector');
disp(S);
end
