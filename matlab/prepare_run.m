function root=prepare_run(project,outputParent)
%PREPARE_RUN Copy MATLAB source and native models into a run folder.
arguments
    project (1,1) string {mustBeMember(project,["vehicle","motor_drive"])}
    outputParent (1,1) string = string(tempname)
end
here=fileparts(mfilename('fullpath'));
repository=fileparts(here);
root=fullfile(outputParent,project);
assert(~isfolder(root) && ~isfile(root),'Portfolio:ExistingRunFolder', ...
    'Choose an output parent without an existing run folder for this project.');
mkdir(root);
copyfile(fullfile(here,project,'*'),root);
if project=="vehicle"
    modelFolder=fullfile(root,'06_Simulink');
else
    modelFolder=fullfile(root,'04_Simulink');
end
copyfile(fullfile(repository,'simulink',project,'*.slx'),modelFolder);
fprintf('Isaac Oguns | %s run folder: %s\n',project,root);
end
