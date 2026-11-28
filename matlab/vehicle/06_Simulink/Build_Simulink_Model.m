function modelPath = Build_Simulink_Model(runSimulation, cycleSpec, dt, outDir)
%BUILD_SIMULINK_MODEL Build the native six-strategy shared-kernel model.
% cycleSpec may be a Load_Drive_Cycle CSV path or cycle struct. Strategy IDs:
% 1 friction only, 2 fixed k=0.5, 3 regen-first, 4 baseline fuzzy,
% 5 PSO rules, 6 GWO rules. The step equations are shared with EV_Simulate.
if nargin < 1 || isempty(runSimulation), runSimulation = true; end
if nargin < 2, cycleSpec = []; end
if nargin < 3 || isempty(dt), dt = 0.1; end
root = fileparts(fileparts(mfilename('fullpath')));
simDir = fullfile(root,'06_Simulink');
if nargin < 4 || isempty(outDir), outDir = fullfile(root,'08_Results','generated'); end
addpath(genpath(root));
P = EV_Parameters();
P.sim.dt = dt;

if isempty(cycleSpec)
    cycle = Generate_Demo_Cycle();
elseif ischar(cycleSpec) || isstring(cycleSpec)
    cycle = Load_Drive_Cycle(char(cycleSpec));
else
    cycle = cycleSpec;
end
cycleInput = [cycle.time_s(:),cycle.speed_kmh(:)/3.6];
defaults = struct('cycleInput',cycleInput,'strategyCode',3,'simStep_s',dt, ...
    'simPsoRules',P.fuzzy.originalRules,'simGwoRules',P.fuzzy.publishedGwoRules);

optimizationFile = fullfile(outDir,'Optimization_Results.mat');
if isfile(optimizationFile)
    loaded = load(optimizationFile,'Optimization_Results');
    if isfield(loaded,'Optimization_Results')
        opt = loaded.Optimization_Results;
        if isfield(opt,'psoRules'), defaults.simPsoRules=opt.psoRules; end
        if isfield(opt,'gwoRules'), defaults.simGwoRules=opt.gwoRules; end
    end
end

model = 'EV_Regenerative_Braking';
modelPath = fullfile(simDir,[model '.slx']);
if bdIsLoaded(model), close_system(model,0); end
new_system(model);
set_param(model,'Solver','FixedStepDiscrete','FixedStep',num2str(dt,'%.15g'), ...
    'StopTime',num2str(cycle.time_s(end),'%.15g'), ...
    'SaveTime','off','SaveOutput','off','SignalLogging','off');
initFcn = ['addpath(genpath(fileparts(fileparts(get_param(bdroot,''FileName''))))); ', ...
    'Init_EV_Simulink_Model(bdroot);'];
set_param(model,'InitFcn',initFcn);
modelWorkspace=get_param(model,'ModelWorkspace');
modelWorkspace.DataSource='Model File';
assignin(modelWorkspace,'evModelDefaults',defaults);

% Drive cycle input subsystem.
drive = [model '/Drive Cycle Input'];
add_subsystem(model,drive,[40 110 200 170]);
add_block('simulink/Sources/From Workspace',[drive '/From Workspace'], ...
    'VariableName','cycleInput','Interpolate','on','Position',[35 45 155 75]);
add_block('built-in/Outport',[drive '/Speed Reference (mps)'], ...
    'Port','1','Position',[205 48 235 68]);
add_line(drive,'From Workspace/1','Speed Reference (mps)/1','autorouting','on');
set_param(drive,'Description','Authoritative 1 Hz target trace; interpolated to the model fixed step.');

% One selector exposes all six strategies to Simulink runs.
selector = [model '/Six Strategy Selector'];
add_subsystem(model,selector,[40 235 200 295]);
add_block('simulink/Sources/Constant',[selector '/Strategy ID 1 to 6'], ...
    'Value','strategyCode','SampleTime','-1','Position',[35 45 155 75]);
add_block('built-in/Outport',[selector '/Selected Strategy ID'], ...
    'Port','1','Position',[205 48 235 68]);
add_line(selector,'Strategy ID 1 to 6/1','Selected Strategy ID/1','autorouting','on');
set_param(selector,'Description', ...
    '1 friction only; 2 fixed k=0.5; 3 regen-first; 4 baseline Mamdani; 5 PSO; 6 GWO.');

% The atomic subsystem calls the same EV_Step code as MATLAB simulation.
plant = [model '/EV Components and Brake Blending'];
add_subsystem(model,plant,[290 100 540 320]);
plantInputs = {'Target Speed mps','Strategy ID'};
signalNames = {'VehicleSpeed_mps','Acceleration_mps2','MotorTorque_Nm', ...
    'MotorSpeed_rpm','RegenerativeForce_N','FrontFrictionForce_N', ...
    'RearFrictionForce_N','BrakeDemand_N','BatteryCurrent_A', ...
    'BatterySOC','RecoveredElectricalPower_W'};
for k = 1:2
    add_block('built-in/Inport',[plant '/' plantInputs{k}], ...
        'Port',num2str(k),'Position',[30 75+65*(k-1) 60 95+65*(k-1)]);
end
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
    [plant '/Shared EV_Step Kernel'], ...
    'FunctionName','EV_Regenerative_Braking_SFcn','Parameters','simStep_s', ...
    'Position',[120 95 290 195]);
for k = 1:11
    y = 25+40*(k-1);
    add_block('built-in/Outport',[plant '/' signalNames{k}], ...
        'Port',num2str(k),'Position',[365 y 395 y+20]);
    add_line(plant,sprintf('Shared EV_Step Kernel/%d',k), ...
        [signalNames{k} '/1'],'autorouting','on');
end
add_line(plant,[plantInputs{1} '/1'],'Shared EV_Step Kernel/1','autorouting','on');
add_line(plant,[plantInputs{2} '/1'],'Shared EV_Step Kernel/2','autorouting','on');
set_param(plant,'Description', ...
    ['Shared EV_Step implements the driver PI, longitudinal vehicle dynamics, ', ...
     'Li 2026 piecewise brake distribution, Mamdani/PSO/GWO strategy logic, ', ...
     'motor efficiency-map and torque/power limits, battery current/SOC limits.']);

% Output subsystem keeps measured signals grouped and named at the model edge.
logger = [model '/Measurements and Logging'];
add_subsystem(model,logger,[650 45 950 475]);
for k = 1:numel(signalNames)
    y = 22+36*(k-1);
    inName = signalNames{k};
    outName = ['Log ' signalNames{k}];
    add_block('built-in/Inport',[logger '/' inName], ...
        'Port',num2str(k),'Position',[25 y 55 y+20]);
    add_block('simulink/Sinks/To Workspace',[logger '/' outName], ...
        'VariableName',['sim_' signalNames{k}], ...
        'SaveFormat','Timeseries','Position',[130 y-2 275 y+22]);
    add_line(logger,[inName '/1'],[outName '/1'],'autorouting','on');
end
set_param(logger,'Description','Plant outputs and battery/braking traces stored as MATLAB timeseries.');

add_line(model,'Drive Cycle Input/1','EV Components and Brake Blending/1','autorouting','on');
add_line(model,'Six Strategy Selector/1','EV Components and Brake Blending/2','autorouting','on');
for k = 1:numel(signalNames)
    h = add_line(model,sprintf('EV Components and Brake Blending/%d',k), ...
        sprintf('Measurements and Logging/%d',k),'autorouting','on');
    set_param(h,'Name',signalNames{k});
end
Isaac_Oguns_Model_Credit(model,'EV regenerative braking');
save_system(model,modelPath);

if runSimulation
    Init_EV_Simulink_Model(model,true);
    if ~exist(outDir,'dir'), mkdir(outDir); end
    strategyNames = {'Mechanical only','Conventional fixed k=0.5', ...
        'Conventional regen-first','Mamdani fuzzy baseline', ...
        'PSO-optimized fuzzy','GWO-optimized fuzzy'};
    simAll = cell(1,6);
    for strategyCode = 1:6
        assignin('base','strategyCode',strategyCode);
        simAll{strategyCode} = sim(model,'ReturnWorkspaceOutputs','on');
    end
    simOutput = struct('simAll',{simAll},'cycle',cycle, ...
        'strategyCodes',1:6,'strategyNames',{strategyNames},'fixedStep_s',dt);
    save(fullfile(outDir,'Simulink_Results.mat'),'simOutput','-v7.3');
    fprintf('Native six-strategy Simulink model saved: %s\n',modelPath);
    fprintf('Six Simulink strategy runs saved to %s\n',fullfile(outDir,'Simulink_Results.mat'));
else
    fprintf('Native six-strategy Simulink model saved: %s\n',modelPath);
end
close_system(model,0);
end

function add_subsystem(~,path,position)
add_block('built-in/Subsystem',path,'Position',position);
children = find_system(path,'SearchDepth',1,'Type','Block');
for k = 2:numel(children)
    delete_block(children{k});
end
end
