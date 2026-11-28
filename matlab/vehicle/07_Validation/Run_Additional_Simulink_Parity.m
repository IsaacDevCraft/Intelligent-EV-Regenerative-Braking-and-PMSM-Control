function checks=Run_Additional_Simulink_Parity(outputDir)
%RUN_ADDITIONAL_SIMULINK_PARITY Verify WLTC and HWFET using the shipped SLX.
% Runs the model at the saved MATLAB trace resolution and reuses reference
% trajectories. Simulation-time overrides leave the default UDDS SLX intact.
root=fileparts(fileparts(mfilename('fullpath')));
if nargin<1 || isempty(outputDir), outputDir=fullfile(root,'08_Results','generated'); end
stored=load(fullfile(outputDir,'Heldout_Cycle_Results.mat'),'suite');
suite=stored.suite;
model='EV_Regenerative_Braking';
load_system(fullfile(root,'06_Simulink',[model '.slx']));
originalVariables=struct();
names={'cycleInput','strategyCode','simStep_s','simPsoRules','simGwoRules'};
for j=1:numel(names)
    name=names{j};
    if evalin('base',sprintf('exist(''%s'',''var'')',name))
        originalVariables.(name)=evalin('base',name);
    end
end
restore=onCleanup(@()restore_base(names,originalVariables)); %#ok<NASGU>
Init_EV_Simulink_Model(model,true);
assignin('base','simStep_s',suite.dt_s);
signals={'VehicleSpeed_mps','BatterySOC','Acceleration_mps2','MotorTorque_Nm', ...
    'MotorSpeed_rpm','RegenerativeForce_N','FrontFrictionForce_N','RearFrictionForce_N', ...
    'BrakeDemand_N','BatteryCurrent_A','RecoveredElectricalPower_W'};
fields={'speed_mps','SOC','acceleration_mps2','motorTorque_Nm','motorSpeed_rpm', ...
    'regenForce_N','frontMechanicalForce_N','rearMechanicalForce_N','brakeDemand_N', ...
    'batteryCurrent_A','regenPower_W'};
cycles={'WLTCClass3b','HWFET'};
rows=cell(0,7);
native=struct();
for c=1:numel(cycles)
    key=cycles{c};
    cycle=suite.cycles.(key);
    assignin('base','cycleInput',[cycle.time_s(:),cycle.speed_kmh(:)/3.6]);
    native.(key)=cell(1,6);
    for j=1:6
        assignin('base','strategyCode',j);
        run=sim(model,'StopTime',num2str(cycle.time_s(end),'%.15g'), ...
            'FixedStep',num2str(suite.dt_s,'%.15g'),'ReturnWorkspaceOutputs','on');
        native.(key){j}=run;
        tr=suite.traces.(key){j};
        for k=1:numel(signals)
            ts=run.get(['sim_' signals{k}]);
            validateattributes(ts.Time,{'double'},{'vector','numel',numel(tr.time_s)});
            timeError=max(abs(ts.Time(:)-tr.time_s(:)));
            assert(timeError<1e-7,'Simulink time grid differs on %s.',key);
            n=numel(ts.Time)-(k>2); % Exclude the MATLAB interval sentinel.
            y=ts.Data(:);
            ref=tr.(fields{k});
            errorMagnitude=abs(y(1:n)-ref(1:n));
            rows(end+1,:)={key,j,suite.strategyNames{j},signals{k},n, ...
                max(errorMagnitude),sqrt(mean(errorMagnitude.^2))}; %#ok<AGROW>
        end
        fprintf('Native parity %s strategy %d/6 completed.\n',key,j);
    end
    checks=cell2table(rows,'VariableNames',{'Cycle','StrategyID','Strategy','Signal', ...
        'ComparedSamples','MaximumAbsoluteDifference','RMSError'});
    writetable(checks,fullfile(outputDir,'Simulink_Additional_Cycle_Parity.csv'));
    save(fullfile(outputDir,'Simulink_Additional_Cycle_Parity.mat'),'native','checks','-v7.3');
end
end

function restore_base(names,original)
for j=1:numel(names)
    name=names{j};
    if isfield(original,name)
        assignin('base',name,original.(name));
    else
        evalin('base',['clear ' name]);
    end
end
end
