function report=Run_Phase2_Protection(rerunOriginal)
%RUN_PHASE2_PROTECTION Reproduce the protection release and validation.
% Run_Phase2_Protection(false) reuses the original-check rerun on disk.
fprintf('Isaac Oguns | PMSM protection validation\n');
root=setup_phase2();
if nargin<1, rerunOriginal=true; end
oldDir=fullfile(root,'results_revalidation');
newDir=fullfile(root,'results_protection');
if ~isfolder(newDir), mkdir(newDir); end
benchFile=fullfile(oldDir,'Bench_Results.mat');
if rerunOriginal || ~isfile(benchFile)
    [report.OriginalChecks,report.OriginalEnergy]=FOC_ValidateBench(oldDir);
else
    A=load(fullfile(oldDir,'Bench_Results.mat'),'checks','summary');
    report.OriginalChecks=A.checks;
    report.OriginalEnergy=A.summary;
end
assert(height(report.OriginalChecks)==118,'FOC:LegacyCheckCount', ...
    'Expected all 118 original bench checks to be present.');
report.OriginalNative=FOC_ValidateNative(oldDir);
[baseline,report.BaselinePeaks]=FOC_BaselineStartupEvidence(newDir);
[report.Protection,cases,traces]=FOC_ValidateProtection(newDir);
report.ProtectedNative=FOC_ValidateProtectedNative(cases,traces,newDir);
FOC_PlotProtection(baseline,traces,newDir);
save(fullfile(newDir,'Protection_Validation_Report.mat'),'report');
if ~all(report.Protection.Checks.Pass) || ~all(report.ProtectedNative.Pass)
    warning('FOC:ProtectionValidationFailed', ...
        'Protection or native parity checks failed. Review the saved validation tables.');
end
end
