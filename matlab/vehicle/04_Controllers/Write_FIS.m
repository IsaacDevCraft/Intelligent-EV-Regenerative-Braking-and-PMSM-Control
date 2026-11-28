function Write_FIS(filePath, fisName, rules, P)
%WRITE_FIS Export a toolbox-readable Mamdani FIS text file.
fid = fopen(filePath,'w');
if fid < 0
    error('Cannot write FIS file: %s',filePath);
end
cleanup = onCleanup(@() fclose(fid));
fprintf(fid,'[System]\nName=''%s''\nType=''mamdani''\nVersion=2.0\n',fisName);
fprintf(fid,'NumInputs=2\nNumOutputs=1\nNumRules=25\n');
fprintf(fid,'AndMethod=''min''\nOrMethod=''max''\nImpMethod=''min''\nAggMethod=''max''\nDefuzzMethod=''centroid''\n');
write_input(fid,1,'z',[0 0.7],P.fuzzy.zMF);
write_input(fid,2,'SOC',[0.3 0.9],P.fuzzy.socMF);
fprintf(fid,'\n[Output1]\nName=''k''\nRange=[0 1]\nNumMFs=5\n');
write_mfs(fid,P.fuzzy.kMF);
fprintf(fid,'\n[Rules]\n');
for i = 1:5
    for j = 1:5
        fprintf(fid,'%d %d, %d (1) : 1\n',i,j,rules(i,j));
    end
end
end

function write_input(fid,index,name,range,mfs)
fprintf(fid,'\n[Input%d]\nName=''%s''\nRange=[%g %g]\nNumMFs=5\n',index,name,range(1),range(2));
write_mfs(fid,mfs);
end

function write_mfs(fid,mfs)
labels = {'VL','L','M','H','VH'};
for k = 1:5
    mf = mfs{k};
    fprintf(fid,'MF%d=''%s'':''%s'',[%s]\n',k,labels{k},mf.type,num2str(mf.p,' %.6g'));
end
end
