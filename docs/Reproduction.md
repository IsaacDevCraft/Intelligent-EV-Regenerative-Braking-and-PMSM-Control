# Reproducing the results

## Evidence audit

From the repository root, run **python tests/verify_evidence.py** with Python 3.8 or newer. It uses only the standard library and verifies the archived result tables and traces.

## MATLAB and Simulink R2024b

The standard simulation workflows use MATLAB and Simulink. The implementation includes its own fuzzy inference, PSO and GWO in MATLAB. Parallel Computing Toolbox is optional for workflows that detect it. See the archived model files for their native Simulink declarations. Historical results, full raw MAT workspaces and optimizer checkpoints are represented by the published CSV evidence in this repository.

From the repository root in MATLAB, prepare local, writable run folders.

~~~
addpath('matlab');
vehicleRun = prepare_run("vehicle");
driveRun = prepare_run("motor_drive");
~~~

Run four base strategies in the quick UDDS smoke test.

~~~
cd(vehicleRun);
setup_project;
udds = fullfile(vehicleRun,'02_Driving_Cycles','UDDS.csv');
run_project(udds,'noopt',false);
~~~

To regenerate the full tuned comparison, run **run_project(udds,'research',true)**. This reruns both optimizers with 20 independent seeds each. It may take several hours. The vehicle dashboard’s validated mode expects the saved optimization results. Select **noopt** or **quick** for an immediate dashboard run. The staged trace inputs cover UDDS, HWFET and the EPA FTP-75 speed trace. Add the NEDC and WLTC Class 3b inputs described in the [third-party notices](Third_Party_Notices.md) to reproduce the whole standard-cycle suite. Its archived numbers are provided in the repository. The supplied cycle extractor requires Python 3.10+ and the official input files, downloaded separately.

In a clean MATLAB session or after removing the vehicle project folders from the path, use the following for the drive. Retain the value of driveRun or recreate it in the new session.

~~~
cd(driveRun);
setup_phase2;
out = fullfile(driveRun,'results_protection');
[report,cases,traces] = FOC_ValidateProtection(out);
FOC_ValidateProtectedNative(cases,traces,out);
FOC_ProtectionDashboard(fullfile(out,'Protection_Results.mat'));
~~~

Open the native protected bench from the staged run folder to use its live scopes.

~~~
open_system(fullfile(driveRun,'04_Simulink','PMSM_FOC_Protection_Bench.slx'));
~~~

The isolated protection benchmarks above can run without historical MAT inputs. The comprehensive **Run_Phase2_Protection** wrapper also reconstructs the old forced-start trace directly from the original benchmark MAT archive, which is held in the historical release. **FOC_ValidateBench** regenerates the original dynamometer trials from source, separately from the protected tests.

The [75-second demo](simulation-demo.html) runs offline. Download the HTML file and open it in a browser, then press Play. It plots archived data, so it does not need a MATLAB license.

## What was run here

The archived MATLAB and Simulink checks were executed in R2024b. A fresh MATLAB launch on the packaging host returned MathWorks license service error 5202. The publication copy’s relative paths, source and models were checked statically. Its archived evidence audit was executed in Python. Repeat the MATLAB smoke commands on a licensed installation to validate a fresh checkout.
