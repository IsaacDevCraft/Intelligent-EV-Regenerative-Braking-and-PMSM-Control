function results = Run_Baseline(cycleFile)
%RUN_BASELINE Run friction, conventional, and published Mamdani cases.
if nargin < 1, cycleFile = []; end
results = run_project(cycleFile,'noopt');
end
