function report=Run_Phase2(v1Root)
%RUN_PHASE2 Generate the motor bench, execute it, and replay V1 read-only.
fprintf('Isaac Oguns | PMSM field-oriented control\n');
root=setup_phase2();
if nargin<1, v1Root=fullfile(fileparts(root),'Intelligent_EV_Regenerative_Braking'); end
outDir=fullfile(root,'results_revalidation');
[report.BenchChecks,report.Energy]=FOC_ValidateBench(outDir);
report.SwitchingWaveform=FOC_ExportWaveform(outDir);
report.NativeParity=FOC_ValidateNative(outDir);
if isfolder(v1Root)
    report.V1Replay=FOC_ReplayV1(v1Root,outDir);
    report.V1DynamicWindows=FOC_ReplayWindows(outDir);
else
    report.V1Replay=table();
    report.V1DynamicWindows=table();
    warning('FOC:V1Unavailable','V1 replay requires a path to the extracted Version 1.0 project.');
end
save(fullfile(outDir,'Validation_Report.mat'),'report');
end
