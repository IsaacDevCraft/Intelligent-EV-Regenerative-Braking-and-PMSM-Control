function T=Run_Fuzzy_Lookup_Accuracy(outputFile,nSamples,seed,gridStep)
%RUN_FUZZY_LOOKUP_ACCURACY Compare fast bilinear Mamdani surface with direct inference.
if nargin<1, outputFile=''; end
if nargin<2 || isempty(nSamples), nSamples=2000; end
if nargin<3 || isempty(seed), seed=20261127; end
if nargin<4 || isempty(gridStep), gridStep=0.0025; end
root=fileparts(fileparts(mfilename('fullpath')));
P=EV_Parameters(); rng(seed,'twister');
controllers={Build_Fuzzy_Controller('baseline',P), ...
    Build_Fuzzy_Controller('published_gwo',P)};
if isfile(fullfile(root,'08_Results','generated','Optimization_Results.mat'))
    tmp=load(fullfile(root,'08_Results','generated','Optimization_Results.mat'),'Optimization_Results');
    if isfield(tmp,'Optimization_Results')
        O=tmp.Optimization_Results;
        if isfield(O,'psoRules'), controllers{end+1}=Build_Fuzzy_Controller('pso',P,O.psoRules); end
        if isfield(O,'gwoRules'), controllers{end+1}=Build_Fuzzy_Controller('gwo',P,O.gwoRules); end
    end
end
rows={};
for c=1:numel(controllers)
    exact=controllers{c}; lookup=Prepare_Fuzzy_Controller(exact,P,gridStep,gridStep);
    z=rand(nSamples,1)*0.7; soc=0.3+0.6*rand(nSamples,1); reference=zeros(nSamples,1);
    for i=1:nSamples, reference(i)=Fuzzy_Inference(z(i),soc(i),exact.rules,P); end
    estimate=arrayfun(@(zi,si)Evaluate_Fuzzy_Lookup(lookup,zi,si),z,soc);
    error=estimate-reference;
    rows(end+1,:)={exact.name,nSamples,seed,lookup.lookupGridStep(1), ...
        lookup.lookupGridStep(2),max(abs(error)),sqrt(mean(error.^2)), ...
        mean(abs(error)),nnz(abs(error)>0.01)}; %#ok<AGROW>
end
T=cell2table(rows,'VariableNames',{'Controller','RandomSamples','Seed','ZGridStep', ...
    'SOCGridStep','MaxAbsoluteKError','RMSKError','MeanAbsoluteKError','ErrorsAbove001'});
if ~isempty(outputFile), writetable(T,outputFile); end
end
