function modelPath = FOC_BuildProtectedBenchModel(outDir,P,Q)
%FOC_BUILDPROTECTEDBENCHMODEL Build the native DC-link protection fixture.
% protectedProfile model workspace variable contains columns
% [time_s, torque_Nm, speed_rpm, chargerCap_W, chargerEnabled, operatorReset].
% benchP and benchQ configure the plant and protection. variantID=1 is
% averaged, 2 switches. The default profile is the recovery fixture.
% Direct simulation yields simout with protectedLogColumns ordering.
here = fileparts(mfilename('fullpath'));
root = fileparts(here);
addpath(root,here);
setup_phase2();
if nargin<1 || isempty(outDir), outDir = here; end
if nargin<2 || isempty(P), P = FOC_Parameters(350,10000); end
if nargin<3 || isempty(Q), Q = FOC_ProtectionParameters(P); end
if ~isfolder(outDir), mkdir(outDir); end

caseSet = FOC_ProtectionCases(P,Q);
defaultCase = find(string({caseSet.Name})=="Recovery_Switching",1);
if isempty(defaultCase), defaultCase = 1; end
C = caseSet(defaultCase);
P = C.P;
Q = C.Q;
profile = C.Profile;
variantID = 1+strcmpi(C.Variant,'switching');
initial = FOC_InitProtectedState(P,Q);
[~,probe] = FOC_ProtectedStep(initial,[0 0 0 0 0],P,Q,'averaged');
names = [{'Time_s'},fieldnames(probe).'];
assert(any(strcmp(names,'Interval')) && ~isfield(probe,'Time_s'), ...
    'FOC_BuildProtectedBenchModel:LogSchema','The protected step must log an interval flag.');

model = 'PMSM_FOC_Protection_Bench';
modelPath = fullfile(outDir,[model '.slx']);
if bdIsLoaded(model)
    assert(strcmp(get_param(model,'Dirty'),'off'), ...
        'FOC_BuildProtectedBenchModel:DirtyModel','Save or close the protected bench before rebuilding.');
    close_system(model,0);
end
new_system(model);
finish = onCleanup(@() close_created(model)); %#ok<NASGU>
mw = get_param(model,'ModelWorkspace');
assignin(mw,'protectedProfile',profile);
assignin(mw,'benchP',P);
assignin(mw,'benchQ',Q);
assignin(mw,'variantID',variantID);
assignin(mw,'protectedLogColumns',names);
set_param(model,'SolverType','Fixed-step','Solver','FixedStepDiscrete', ...
    'FixedStep','benchP.Ts','StartTime','0','StopTime','protectedProfile(end,1)', ...
    'SignalLogging','off','SaveTime','off','SaveOutput','off','SaveState','off', ...
    'SaveFinalState','off','ReturnWorkspaceOutputs','on');
set_param(model,'Description',['Protected PMSM bench with a prescribed shaft speed, ', ...
    'capacitive DC link, simulated charger and brake chopper. ', ...
    'The discrete S-function executes the protection and machine step once per controller interval.']);
init = ['f=get_param(bdroot,''FileName''); root=fileparts(fileparts(f)); ', ...
    'addpath(root); setup_phase2();'];
if strcmpi(char(outDir),here), set_param(model,'InitFcn',init); end

inputs = [model '/Protection Scenario'];
core = [model '/Protected FOC and DC Link'];
outputs = [model '/Interval Measurements'];
subsystem(inputs,[50 100 230 164]);
subsystem(core,[320 78 565 184]);
subsystem(outputs,[650 100 855 164]);
add_block('simulink/Sources/From Workspace',[inputs '/Scenario Commands'], ...
    'VariableName','FOC_LatchedProtectionProfile(protectedProfile,benchP.Ts)', ...
    'SampleTime','benchP.Ts', ...
    'Interpolate','off','ZeroCross','off','OutputAfterFinalValue','Holding final value', ...
    'Position',[34 43 163 78]);
add_block('built-in/Outport',[inputs '/Bench Input'], ...
    'Port','1','Position',[223 50 260 73]);
add_line(inputs,'Scenario Commands/1','Bench Input/1','autorouting','on');
set_param(inputs,'Description',['Time profile supplies torque, shaft speed, charge-power cap, ', ...
    'charger enable and operator reset. Inputs are held between samples.']);

add_block('built-in/Inport',[core '/Bench Input'], ...
    'Port','1','Position',[35 65 70 90]);
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
    [core '/Protected Machine Step'], ...
    'FunctionName','FOC_ProtectedBench_SFcn', ...
    'Parameters','benchP,benchQ,variantID,protectedProfile(end,1),protectedLogColumns', ...
    'Position',[125 55 305 102]);
add_block('built-in/Outport',[core '/Completed Interval'], ...
    'Port','1','Position',[370 65 402 90]);
add_line(core,'Bench Input/1','Protected Machine Step/1','autorouting','on');
add_line(core,'Protected Machine Step/1','Completed Interval/1','autorouting','on');
set_param(core,'Description',['Machine, current PI, ideal inverter, DC link, ', ...
    'charge supervisor, chopper and fault state are executed each interval.']);

add_block('built-in/Inport',[outputs '/Completed Interval'], ...
    'Port','1','Position',[35 49 70 73]);
add_block('simulink/Sinks/To Workspace',[outputs '/simout'], ...
    'VariableName','simout','SaveFormat','Timeseries','Decimation','1', ...
    'MaxDataPoints','inf','Position',[145 43 250 80]);
add_line(outputs,'Completed Interval/1','simout/1','autorouting','on');
set_param(outputs,'Description',['The first row has Interval=0. Following rows log the completed ', ...
    'interval at its right endpoint. Time_s in the vector is the interval start.']);
line = add_line(model,'Protection Scenario/1','Protected FOC and DC Link/1','autorouting','on');
set_param(line,'Name','Torque, speed, charge limit, enable, reset');
line = add_line(model,'Protected FOC and DC Link/1','Interval Measurements/1','autorouting','on');
set_param(line,'Name','Completed protection interval');

groups = {
    'Requested and delivered torque','Torque (N m)', ...
        {'TorqueCmd_Nm','ReferenceTorque_Nm','MeanTorque_Nm'}, ...
        {'Requested','Permitted reference','Achieved'};
    'Raw measured phase peak','Current (A peak)', ...
        {'CurrentPeakPhase_A','RefCurrent_A','=benchQ.PhaseTrip_A'}, ...
        {'Highest phase magnitude','Reference dq norm','Phase trip threshold'};
    'd-axis current','Current (A peak)', ...
        {'IdReference_A','IdEnd_A'}, {'d-axis reference','d-axis measured'};
    'q-axis current','Current (A peak)', ...
        {'IqReference_A','IqEnd_A'}, {'q-axis reference','q-axis measured'};
    'DC link voltage','Voltage (V)', ...
        {'BusStart_V','BusEnd_V','=benchQ.ChopperOn_V','=benchQ.OvervoltageTrip_V'}, ...
        {'Start of interval','End of interval','Chopper on threshold','Overvoltage trip threshold'};
    'DC power and charger acceptance','Power (W)', ...
        {'InverterDC_W','ChargerAccepted_W','Chopper_W'}, ...
        {'Signed inverter DC input','Charger acceptance','Chopper dissipation'};
    'Protection mode and fault','Code', ...
        {'Mode','FaultCode','SyncRejected','ResetAccepted'}, ...
        {'Protection mode','Fault code','Synchronization rejected','Reset accepted'};
    'Synchronization voltage','Voltage (V)', ...
        {'BackEMF_V','SyncLimit_V'}, {'Open-circuit back EMF','Synchronization limit'};
    'Prescribed shaft speed','Speed (rpm)', ...
        {'ShaftSpeed_rpm'}, {'Prescribed shaft speed'}
    };
FOC_AddBenchScopes(model,'Protected FOC and DC Link/1',names,groups);
Isaac_Oguns_Model_Credit(model,'PMSM synchronization and protection');
save_system(model,modelPath);
end

function subsystem(path,position)
add_block('built-in/Subsystem',path,'Position',position);
children = find_system(path,'SearchDepth',1,'Type','Block');
for k=2:numel(children), delete_block(children{k}); end
end

function close_created(model)
if bdIsLoaded(model), close_system(model,0); end
end
