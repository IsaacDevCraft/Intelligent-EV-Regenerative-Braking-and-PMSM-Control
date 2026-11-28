function results = Run_Comparison(cycleFile)
%RUN_COMPARISON Run six strategies with a quick equal-budget PSO/GWO search.
if nargin < 1, cycleFile = []; end
results = run_project(cycleFile,'quick');
end
