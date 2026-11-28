function audit=Validate_Parameter_Crosswalk(outputFile)
%VALIDATE_PARAMETER_CROSSWALK Ensure every P.* assignment has provenance row.
root=fileparts(fileparts(mfilename('fullpath')));
if nargin<1 || isempty(outputFile)
    outputFile=fullfile(root,'08_Results','generated','Parameter_Crosswalk_Audit.csv');
end
source=fileread(fullfile(root,'01_Parameters','EV_Parameters.m'));
tokens=regexp(source,'(?m)^\s*P\.([\w\.]+)\s*=','tokens');
active=unique(string(cellfun(@(x)x{1},tokens,'UniformOutput',false)));
db=readtable(fullfile(root,'10_Documentation','Parameter_Database.csv'),'TextType','string');
missing=setdiff(active,db.parameter);
rows=cell(numel(active),4);
for k=1:numel(active)
    id=find(db.parameter==active(k),1);
    if isempty(id)
        rows(k,:)={active(k),'MISSING','','No traceability row'};
    else
        rows(k,:)={active(k),'PRESENT',db.evidence_class(id),db.exact_source(id)};
    end
end
audit=cell2table(rows,'VariableNames',{'Parameter','CrosswalkStatus','EvidenceClass','ExactSource'});
writetable(audit,outputFile);
if ~isempty(missing)
    error('Parameter crosswalk is missing active parameters: %s',strjoin(missing,', '));
end
fprintf('Parameter crosswalk audit passed: %d unique assignments have source rows.\n',numel(active));
end
