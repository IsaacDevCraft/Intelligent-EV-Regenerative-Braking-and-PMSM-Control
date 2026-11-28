function EV_Regenerative_Braking_SFcn(block)
%EV_REGENERATIVE_BRAKING_SFCN Level-2 wrapper around the shared EV_Step kernel.
setup(block);
end

function setup(block)
block.NumInputPorts = 2;
block.NumOutputPorts = 11;
block.SetPreCompPortInfoToDefaults;
block.InputPort(1).Dimensions = 1; % reference vehicle speed [m/s]
block.InputPort(2).Dimensions = 1; % strategy ID, 1..6
block.InputPort(1).DirectFeedthrough = true;
block.InputPort(2).DirectFeedthrough = true;
for k = 1:block.NumOutputPorts
    block.OutputPort(k).Dimensions = 1;
end
block.NumDialogPrms = 1;
block.SampleTimes = [block.DialogPrm(1).Data 0];
block.RegBlockMethod('PostPropagationSetup', @postPropagationSetup);
block.RegBlockMethod('InitializeConditions', @initializeConditions);
block.RegBlockMethod('Outputs', @outputs);
block.RegBlockMethod('Update', @update);
end

function postPropagationSetup(block)
names = {'vehicleSpeed','batterySOC','previousMotorTorque','driverIntegral'};
block.NumDworks = numel(names);
for k = 1:numel(names)
    block.Dwork(k).Name = names{k};
    block.Dwork(k).Dimensions = 1;
    block.Dwork(k).DatatypeID = 0;
    block.Dwork(k).Complexity = 'Real';
    block.Dwork(k).UsedAsDiscState = true;
end
end

function initializeConditions(block)
P = EV_Parameters();
block.Dwork(1).Data = 0;
block.Dwork(2).Data = P.battery.SOC0;
block.Dwork(3).Data = 0;
block.Dwork(4).Data = 0;
end

function outputs(block)
s = sharedStep(block);
values = [s.speed_mps; s.acceleration_mps2; s.motorTorque_Nm; ...
    s.motorSpeed_rpm; s.regenForce_N; s.frontMechanicalForce_N; ...
    s.rearMechanicalForce_N; s.brakeDemand_N; s.batteryCurrent_A; ...
    s.SOC; s.regenPower_W];
for k = 1:numel(values)
    block.OutputPort(k).Data = values(k);
end
end

function update(block)
s = sharedStep(block);
block.Dwork(1).Data = s.nextSpeed_mps;
block.Dwork(2).Data = s.nextSOC;
block.Dwork(3).Data = s.nextMotorTorque_Nm;
block.Dwork(4).Data = s.nextDriverIntegral;
end

function s = sharedStep(block)
P = EV_Parameters();
state = struct('speed_mps',block.Dwork(1).Data, ...
    'SOC',block.Dwork(2).Data, ...
    'previousMotorTorque_Nm',block.Dwork(3).Data, ...
    'driverIntegral',block.Dwork(4).Data);
strategyID = round(block.InputPort(2).Data);
controller = controller_for_id(strategyID,P);
dt = block.DialogPrm(1).Data;
s = EV_Step(block.InputPort(1).Data,state,P,controller,dt);
end

function controller = controller_for_id(id,P)
persistent preparedFuzzy
if isempty(preparedFuzzy), preparedFuzzy=cell(1,6); end
switch id
    case 1
        controller = struct('name','Mechanical only','type','fixed','k',0,'rules',P.fuzzy.originalRules);
    case 2
        controller = struct('name','Conventional fixed k=0.5','type','fixed','k',0.5,'rules',P.fuzzy.originalRules);
    case 3
        controller = struct('name','Conventional regen-first','type','fixed','k',1,'rules',P.fuzzy.originalRules);
    case 4
        controller = Build_Fuzzy_Controller('baseline',P);
    case 5
        rules = P.fuzzy.originalRules;
        if evalin('base','exist(''simPsoRules'',''var'')')
            rules = evalin('base','simPsoRules');
        end
        controller = Build_Fuzzy_Controller('simulink_pso',P,rules);
    case 6
        rules = P.fuzzy.publishedGwoRules;
        if evalin('base','exist(''simGwoRules'',''var'')')
            rules = evalin('base','simGwoRules');
        end
        controller = Build_Fuzzy_Controller('simulink_gwo',P,rules);
    otherwise
        error('Simulink strategy ID must be an integer from 1 through 6.');
end
if strcmpi(controller.type,'fuzzy')
    cached=preparedFuzzy{id};
    if isempty(cached) || ~isequal(cached.rules,controller.rules)
        preparedFuzzy{id}=Prepare_Fuzzy_Controller(controller,P);
    end
    controller=preparedFuzzy{id};
end
end
