function setup_project()
%SETUP_PROJECT Add all project functions to the MATLAB path.
root = fileparts(mfilename('fullpath'));
addpath(genpath(root));
fprintf('Isaac Oguns | EV braking project ready\n');
end
