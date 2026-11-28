function root=setup_phase2()
%SETUP_PHASE2 Add only this project and its own source folders to the path.
root=fileparts(mfilename('fullpath'));
addpath(root);
folders={'02_Control','03_Plant','04_Simulink','05_Validation','06_Integration', ...
    '07_Protection','08_Dashboard'};
for k=1:numel(folders)
    candidate=fullfile(root,folders{k});
    if isfolder(candidate), addpath(candidate); end
end
end
