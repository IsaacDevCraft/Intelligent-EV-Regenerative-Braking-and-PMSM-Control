function parity=FOC_ValidateNative(outDir)
%FOC_VALIDATENATIVE Verify native Simulink scheduling against MATLAB.
setup_phase2;
if nargin<1 || isempty(outDir)
    outDir=fullfile(fileparts(fileparts(mfilename('fullpath'))),'results');
end
if ~isfolder(outDir), mkdir(outDir); end
oldConfig=Simulink.fileGenControl('getConfig');
cache=tempname;
Simulink.fileGenControl('set','CacheFolder',cache,'CodeGenFolder',cache,'createDir',true);
restore=onCleanup(@()Simulink.fileGenControl('setConfig','config',oldConfig)); %#ok<NASGU>
P=FOC_Parameters();
root=fileparts(fileparts(mfilename('fullpath')));
modelPath=fullfile(root,'04_Simulink','PMSM_FOC_Bench.slx');
if ~isfile(modelPath), modelPath=FOC_BuildBenchModel([],P); end
load_system(modelPath);
mdl='PMSM_FOC_Bench';
nominal=[0 45 1000;.025 -45 1000;.050 0 1000;.075 0 1000];
highSpeed=[0 100 9000;.05 -100 9000;.1 -100 9000];
H=FOC_Parameters(350,10000);
[id,iq]=FOC_CurrentReference(0,highSpeed(1,3)*2*pi/60,H.Vdc,H);
profiles={nominal;nominal;highSpeed;highSpeed};
parameters={P;P;H;H};
initials={[0;0];[0;0];[id;iq];[id;iq]};
caseNames=["Nominal";"Nominal";"FieldWeakening";"FieldWeakening"];
mode=["averaged";"switching";"averaged";"switching"];
summary=zeros(4,5);
simulinkTrace=cell(4,1);
matlabTrace=cell(4,1);
for k=1:4
    profile=profiles{k};
    Q=parameters{k};
    x=[profile(:,1:2),profile(:,3)*2*pi/60,repmat(Q.Vdc,size(profile,1),1)];
    si=Simulink.SimulationInput(mdl);
    si=si.setVariable('benchInput',x,'Workspace',mdl);
    si=si.setVariable('benchP',Q,'Workspace',mdl);
    si=si.setVariable('benchInitialCurrent',initials{k},'Workspace',mdl);
    si=si.setVariable('variantID',1+double(mode(k)=="switching"),'Workspace',mdl);
    so=sim(si);
    ts=so.get('simout');
    result=ts.Data;
    if size(result,1)~=numel(ts.Time)
        result=reshape(permute(result,[3 1 2]),numel(ts.Time),[]);
    end
    T=FOC_RunBench(profile,Q,mode(k),initials{k});
    measured=result(result(:,34)==1,:);
    reference=table2array(T(T.Interval==1,:));
    names=FOC_BenchLogColumns();
    assert(size(measured,2)==numel(names) && isequal(size(measured),size(reference)), ...
        'FOC_ValidateNative:UnexpectedLogSize','Simulink and MATLAB logs have different interval dimensions.');
    assert(isequal(isfinite(measured),isfinite(reference)) && ...
        isequaln(measured(~isfinite(reference)),reference(~isfinite(reference))), ...
        'FOC_ValidateNative:UnexpectedNaN','Simulink and MATLAB logs have different nonfinite values.');
    finite=isfinite(reference);
    delta=abs(measured-reference);
    delta(~finite)=0;
    largest=max(delta,[],1)';
    maxRelative=max(delta(finite)./max(1,abs(reference(finite))));
    maxTime=max(abs(ts.Time(result(:,34)==1)-reference(:,1)-Q.Ts));
    summary(k,:)=[height(T)-1,max(largest),maxRelative,maxTime, ...
        double(maxRelative<=1e-9 && maxTime<=1e-10)];
    detail=table(string(names(:)),largest,'VariableNames',{'Signal','MaximumAbsoluteDelta'});
    if k<=2
        name="Native_Parity_"+mode(k)+".csv";
    else
        name="Native_Parity_FieldWeakening_"+mode(k)+".csv";
    end
    writetable(detail,fullfile(outDir,name));
    simulinkTrace{k}=array2table(measured,'VariableNames',names);
    matlabTrace{k}=T;
end
parity=array2table(summary,'VariableNames',{'Intervals','MaximumAbsoluteDelta', ...
    'MaximumScaledDelta','MaximumTimeAlignment_s','Pass'});
parity=addvars(parity,caseNames,mode,'Before',1,'NewVariableNames',{'Case','Inverter'});
parity.Pass=logical(parity.Pass);
writetable(parity,fullfile(outDir,'Native_Parity.csv'));
save(fullfile(outDir,'Native_Parity.mat'),'parity','simulinkTrace','matlabTrace', ...
    'profiles','parameters','initials');
disp(parity);
end
