function D=FOC_ValidateProtectedNative(cases,traces,outDir)
%FOC_VALIDATEPROTECTEDNATIVE Compare live native execution to MATLAB.
root=setup_phase2();
if nargin<3 || isempty(outDir), outDir=fullfile(root,'results_protection'); end
if ~isfolder(outDir), mkdir(outDir); end
oldConfig=Simulink.fileGenControl('getConfig');
cache=tempname;
Simulink.fileGenControl('set','CacheFolder',cache,'CodeGenFolder',cache,'createDir',true);
restore=onCleanup(@()Simulink.fileGenControl('setConfig','config',oldConfig)); %#ok<NASGU>
modelPath=fullfile(root,'04_Simulink','PMSM_FOC_Protection_Bench.slx');
if ~isfile(modelPath), modelPath=FOC_BuildProtectedBenchModel(); end
load_system(modelPath);
model='PMSM_FOC_Protection_Bench';
scopes=find_system(model,'SearchDepth',1,'BlockType','Scope');
assert(numel(scopes)>=9,'FOC:MissingScopes','Expected nine top-level native protection scopes.');
values=zeros(numel(cases),5);
for k=1:numel(cases)
    C=cases(k);
    [native,raw]=FOC_RunProtectedNative(C.Profile,C.P,C.Q,C.Variant,modelPath);
    matlab=traces{k};
    assert(isequal(native.Properties.VariableNames,matlab.Properties.VariableNames) && ...
        height(native)==height(matlab),'FOC:NativeProtectionShape','Trace sizes or channel names differ.');
    y=table2array(native);
    x=table2array(matlab);
    finite=isfinite(x);
    assert(isequal(isfinite(y),finite) && isequaln(x(~finite),y(~finite)), ...
        'FOC:NativeProtectionNonfinite','MATLAB and Simulink do not agree on nonfinite fields.');
    d=abs(y(finite)-x(finite));
    maxAbs=max(d);
    maxScaled=max(d./max(1,abs(x(finite))));
    maxTime=max(abs(raw.Time(2:end)-matlab.Time_s-C.P.Ts));
    values(k,:)=[height(native),width(native),maxAbs,maxScaled,maxTime];
end
D=array2table(values,'VariableNames',{'Intervals','Channels','MaxAbsoluteDifference', ...
    'MaxScaledDifference','MaxTimeDisagreement_s'});
D=addvars(D,string({cases.Name})',string({cases.Variant})','Before',1, ...
    'NewVariableNames',{'Case','Inverter'});
D.Pass=D.MaxScaledDifference<=1e-9 & D.MaxTimeDisagreement_s<=1e-10;
writetable(D,fullfile(outDir,'Native_Protection_Parity.csv'));
scopeNames=table(string(scopes(:)),'VariableNames',{'NativeScope'});
writetable(scopeNames,fullfile(outDir,'Native_Protection_Scopes.csv'));
save(fullfile(outDir,'Native_Protection_Parity.mat'),'D','scopeNames');
disp(D);
end
