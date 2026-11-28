function modelPath = FOC_BuildBenchModel(outDir,P)
%FOC_BUILDBENCHMODEL Build a native, fixed-step PMSM FOC dynamometer model.
% Model workspace variables:
%   benchInput: [time_s, torque_command_Nm, omega_rad_s, dc_bus_V];
%               time starts at 0 and ends on a controller sample.
%   benchP: plant and controller parameters from FOC_Parameters.
%   variantID: 1 averaged poles, 2 center-aligned switching.
%   benchInitialCurrent: optional starting [id;iq] in amperes, default [0;0].
% The To Workspace block returns a timeseries named simout. Column order is
% FOC_BenchLogColumns(). Row one is an initial placeholder; subsequent rows
% are completed intervals. simout.Time is the right endpoint, while data
% column one is the interval start in seconds.
%
% In SimulationInput use setVariable(...,'Workspace','PMSM_FOC_Bench') to
% override model workspace values. With the saved model loaded, assignin
% on get_param(model,'ModelWorkspace') is also supported.
here = fileparts(mfilename('fullpath'));
root = fileparts(here);
addpath(root,here,fullfile(root,'02_Control'),fullfile(root,'03_Plant'));
if nargin<1 || isempty(outDir), outDir = here; end
if nargin<2 || isempty(P), P = FOC_Parameters(); end
if ~isfolder(outDir), mkdir(outDir); end
model = 'PMSM_FOC_Bench';
modelPath = fullfile(outDir,[model '.slx']);
if bdIsLoaded(model)
    assert(strcmp(get_param(model,'Dirty'),'off'),'PMSM_FOC_Bench:DirtyModel', ...
        'Save or close the open bench model before rebuilding it.');
    close_system(model,0);
end
new_system(model);
finish = onCleanup(@() close_created(model)); %#ok<NASGU>
mw = get_param(model,'ModelWorkspace');
time = P.Ts*[0;50;200;350;500];
defaultSpeed = 3000*2*pi/60;
benchInput = [time,[0;25;-25;0;0], ...
    repmat(defaultSpeed,size(time)),repmat(P.Vdc,size(time))];
assignin(mw,'benchInput',benchInput);
assignin(mw,'benchP',P);
assignin(mw,'variantID',1);
assignin(mw,'benchInitialCurrent',[0;0]);
assignin(mw,'benchLogColumns',FOC_BenchLogColumns());
set_param(model,'SolverType','Fixed-step','Solver','FixedStepDiscrete', ...
    'FixedStep','benchP.Ts','StartTime','0','StopTime','benchInput(end,1)', ...
    'SignalLogging','off','SaveTime','off','SaveOutput','off','SaveState','off', ...
    'SaveFinalState','off','ReturnWorkspaceOutputs','on');
set_param(model,'Description',['Discrete PMSM bench with prescribed shaft speed. ', ...
    'The S-function runs shared FOC and ideal inverter/PMSM equations once per control step. ', ...
    'Select 1 for averaged pole duty or 2 for center-aligned two-level switching.']);
% Initialize the source path when the saved project model opens directly.
init = ['f=get_param(bdroot,''FileName''); root=fileparts(fileparts(f)); ', ...
    'addpath(root,fullfile(root,''04_Simulink''),fullfile(root,''02_Control''),', ...
    'fullfile(root,''03_Plant''));'];
% The project-path callback is helpful for the distributed model. When
% building outside its project folder, the builder has added those paths.
if strcmpi(char(outDir),here), set_param(model,'InitFcn',init); end

inputs = [model '/Bench Command Profile'];
core = [model '/Field Oriented Control and PMSM'];
outputs = [model '/Interval Measurements'];
subsystem(inputs,[50 100 230 165]);
subsystem(core,[320 80 565 185]);
subsystem(outputs,[660 100 855 165]);

add_block('simulink/Sources/From Workspace',[inputs '/Workspace Command'], ...
    'VariableName','benchInput','SampleTime','benchP.Ts', ...
    'Interpolate','off','ZeroCross','off','OutputAfterFinalValue','Holding final value', ...
    'Position',[35 45 165 77]);
add_block('built-in/Outport',[inputs '/Torque Speed Bus'], ...
    'Port','1','Position',[230 50 265 73]);
add_line(inputs,'Workspace Command/1','Torque Speed Bus/1','autorouting','on');

add_block('built-in/Inport',[core '/Bench Command'], ...
    'Port','1','Position',[30 63 60 87]);
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
    [core '/Discrete FOC and Machine'], ...
    'FunctionName','FOC_Bench_SFcn', ...
    'Parameters','benchP,variantID,benchInput(end,1),benchInitialCurrent', ...
    'Position',[120 50 305 100]);
add_block('built-in/Outport',[core '/Completed Interval'], ...
    'Port','1','Position',[365 63 398 87]);
add_line(core,'Bench Command/1','Discrete FOC and Machine/1','autorouting','on');
add_line(core,'Discrete FOC and Machine/1','Completed Interval/1','autorouting','on');
set_param(core,'Description',['Torque reference and sampled PI current loops feed SVPWM. ', ...
    'The selected ideal inverter and dq PMSM return integrated DC, AC, copper and shaft energy.']);

add_block('built-in/Inport',[outputs '/Completed Interval'], ...
    'Port','1','Position',[35 49 70 73]);
add_block('simulink/Sinks/To Workspace',[outputs '/simout'], ...
    'VariableName','simout','SaveFormat','Timeseries','Decimation','1', ...
    'MaxDataPoints','inf','Position',[145 43 250 80]);
add_line(outputs,'Completed Interval/1','simout/1','autorouting','on');
set_param(outputs,'Description',['simout vector uses FOC_BenchLogColumns. ', ...
    'The initial row has Interval = 0. Following rows report the completed period.']);

line = add_line(model,'Bench Command Profile/1','Field Oriented Control and PMSM/1','autorouting','on');
set_param(line,'Name','Torque, shaft speed, DC bus');
line = add_line(model,'Field Oriented Control and PMSM/1','Interval Measurements/1','autorouting','on');
set_param(line,'Name','Completed interval');
groups = {
    'Torque tracking','Torque (N m)', ...
        {'Command_Nm','Reference_Nm','MeanTorque_Nm'}, {'Requested','Feasible reference','Achieved'};
    'd-axis current','Current (A peak)', ...
        {'IdReference_A','IdMean_A'}, {'d-axis reference','d-axis measured'};
    'q-axis current','Current (A peak)', ...
        {'IqReference_A','IqMean_A'}, {'q-axis reference','q-axis measured'};
    'DC bus voltage','Voltage (V)', ...
        {'Bus_V'}, {'DC bus'};
    'Power conversion','Power (W)', ...
        {'DC_W','AC_W','Electromagnetic_W','Copper_W'}, ...
        {'Signed DC power','Signed AC power','Electromagnetic power','Copper loss'}
    };
FOC_AddBenchScopes(model,'Field Oriented Control and PMSM/1',FOC_BenchLogColumns(),groups);
Isaac_Oguns_Model_Credit(model,'PMSM field-oriented control');
save_system(model,modelPath);
end

function subsystem(path,position)
add_block('built-in/Subsystem',path,'Position',position);
children = find_system(path,'SearchDepth',1,'Type','Block');
for k=2:numel(children)
    delete_block(children{k});
end
end

function close_created(model)
if bdIsLoaded(model), close_system(model,0); end
end
