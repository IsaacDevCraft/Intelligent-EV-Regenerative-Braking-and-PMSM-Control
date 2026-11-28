function T = Run_Standard_Cycle_Trace_Audit(outputFile)
%RUN_STANDARD_CYCLE_TRACE_AUDIT Verify duration and source-trace invariants.
if nargin < 1, outputFile = ''; end
root = fileparts(fileparts(mfilename('fullpath')));
cycleDir = fullfile(root,'02_Driving_Cycles');
files = {'UDDS.csv','FTP75.csv','NEDC.csv','WLTC_Class3b.csv','HWFET.csv'};
expected = readtable(fullfile(cycleDir,'Cycle_Statistics.csv'),'TextType','string');
traces = cell(size(files));
rows = {};
for i = 1:numel(files)
    tr = Load_Drive_Cycle(fullfile(cycleDir,files{i}));
    traces{i} = tr;
    time = tr.time_s; speed = tr.speed_kmh;
    duration = time(end)-time(1);
    distance = trapz(time,speed)/3600;
    peakSpeed = max(speed);
    uniform = all(diff(time)==1) && time(1)==0 && speed(1)==0 && speed(end)==0;
    pass = uniform && numel(time)==expected.samples(i) && ...
        duration==expected.duration_s(i) && ...
        abs(distance-expected.distance_km_trapezoidal(i))<1e-6 && ...
        abs(peakSpeed-expected.max_speed_kmh(i))<1e-6;
    rows(end+1,:) = {files{i},'Trace length, time, integrated distance, max speed', ...
        sprintf('%d samples, %.0f s, %.7f km, %.7f km/h',numel(time),duration,distance,peakSpeed), ...
        char(expected.source(i)),pass}; %#ok<AGROW>
end
udds = traces{1}.speed_kmh; ftp = traces{2}.speed_kmh;
equalSegments = numel(udds)==1370 && numel(ftp)==1875 && ...
    isequal(ftp(1:1370),udds) && isequal(ftp(1370:1875),udds(1:506));
rows(end+1,:) = {'FTP75.csv','UDDS cold and hot-start overlap', ...
    sprintf('Exact sample equality: %d',equalSegments), ...
    'US EPA FTP and UDDS schedules, shared endpoint at t=1369; 600 s soak excluded',equalSegments};
nedc = traces{3}.speed_kmh;
eceRepeat = numel(nedc)==1181 && isequal(nedc(1:196),nedc(196:391), ...
    nedc(391:586),nedc(586:781));
rows(end+1,:) = {'NEDC.csv','Four 195 s urban segments and 400 s extra-urban', ...
    sprintf('Identical urban traces: %d',eceRepeat), ...
    'UN Regulation 83 Annex 4a and US EPA ECE/EUDC samples',eceRepeat};
wltc = traces{4}.speed_kmh;
expectedPhases = readtable(fullfile(cycleDir,'WLTC_Phase_Checksums.csv'),'TextType','string');
segments = [0 589;590 1022;1023 1477;1478 1800];
for i = 1:size(segments,1)
    if numel(wltc)==1801
        phaseSum = sum(wltc(segments(i,1)+1:segments(i,2)+1));
    else
        phaseSum = NaN;
    end
    phaseExpected = expectedPhases.published_checksum_kmh(i);
    rows(end+1,:) = {'WLTC_Class3b.csv',[char(expectedPhases.phase(i)) ' phase checksum'], ...
        sprintf('%.1f vs %.1f km/h',phaseSum,phaseExpected), ...
        'ADR 79/05 Schedule 4 Annex 1 Table A1/13',abs(phaseSum-phaseExpected)<0.05}; %#ok<AGROW>
end
hwy = readmatrix(fullfile(cycleDir,'official_source','epa_hwycol.txt'), ...
    'FileType','text','NumHeaderLines',2,'Delimiter',char(9));
match = isequal(hwy(:,1),traces{5}.time_s) && ...
    max(abs(1.609344*hwy(:,2)-traces{5}.speed_kmh))<=5.1e-7;
rows(end+1,:) = {'HWFET.csv','Sample-by-sample EPA conversion', ...
    sprintf('%d source samples; maximum speed delta %.3g km/h',size(hwy,1), ...
    max(abs(1.609344*hwy(:,2)-traces{5}.speed_kmh))), ...
    'US EPA hwycol.txt; 1 mph = 1.609344 km/h',match};
T = cell2table(rows,'VariableNames',{'CycleFile','Check','Observed','Reference','Pass'});
if ~isempty(outputFile), writetable(T,outputFile); end
end
