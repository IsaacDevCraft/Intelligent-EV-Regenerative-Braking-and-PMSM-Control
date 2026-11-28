function paths=Export_Cycle_Time_Series(training,heldout,outputDir)
%EXPORT_CYCLE_TIME_SERIES Export aligned numeric signals already in the MAT files.
% Each final row contains terminal state. Interval signals at that row use
% the preceding interval's display sentinel, as documented by EV_Simulate.
traceDir=fullfile(outputDir,'cycle_traces');
if ~isfolder(traceDir), mkdir(traceDir); end
paths=strings(1+numel(heldout.cycleNames),1);
paths(1)=write_cycle('UDDS',{training.Name},{training.Trace});
for k=1:numel(heldout.cycleNames)
    name=heldout.cycleNames{k};
    traces=heldout.traces.(matlab.lang.makeValidName(name));
    paths(k+1)=write_cycle(name,heldout.strategyNames,traces);
end

    function path=write_cycle(name,strategies,traces)
        numeric={'time_s','referenceSpeed_mps','speed_mps','acceleration_mps2','distance_m','SOC', ...
            'motorTorque_Nm','motorSpeed_rpm','regenerativeWheelTorque_Nm','frontFrictionTorque_Nm', ...
            'rearFrictionTorque_Nm','regenForce_N','frontMechanicalForce_N','rearMechanicalForce_N', ...
            'brakeDemand_N','brakeActual_N','tractionForce_N','batteryCurrent_A','batteryPower_W', ...
            'regenPower_W','cumulativeRegenEnergy_kWh','brakeIntensity','infeasible', ...
            'eceViolation','motorViolation','currentViolation','socViolation'};
        rows=cell(numel(strategies),1);
        for i=1:numel(strategies)
            trace=traces{i};
            columns=cellfun(@(field)trace.(field),numeric,'UniformOutput',false);
            T=table(columns{:},'VariableNames',numeric);
            T=addvars(T,repmat(string(strategies{i}),height(T),1), ...
                'Before',1,'NewVariableNames','Strategy');
            T.IsTerminalSample=false(height(T),1);
            T.IsTerminalSample(end)=true;
            rows{i}=T;
        end
        path=string(fullfile(traceDir,[matlab.lang.makeValidName(name) '.csv']));
        writetable(vertcat(rows{:}),path);
    end
end
