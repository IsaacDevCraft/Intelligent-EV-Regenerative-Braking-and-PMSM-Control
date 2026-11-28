function files = Fetch_Standard_Cycles()
%FETCH_STANDARD_CYCLES Return the included, source-verified 1 Hz schedules.
% Run Extract_Official_Cycles.py to rebuild these CSVs from the bundled EPA
% text files and official WLTP regulatory table export.
cycleDir = fileparts(mfilename('fullpath'));
names = {'UDDS.csv','FTP75.csv','NEDC.csv','WLTC_Class3b.csv'};
for k = 1:numel(names)
    path = fullfile(cycleDir,names{k});
    if ~isfile(path)
        error('Verified schedule is missing: %s. Run Extract_Official_Cycles.py.',path);
    end
    cycle = Load_Drive_Cycle(path);
    if ~isfinite(cycle.time_s(end)) || cycle.time_s(1) ~= 0
        error('Invalid time axis in %s.',path);
    end
end
files = struct('UDDS',fullfile(cycleDir,names{1}), ...
    'FTP75',fullfile(cycleDir,names{2}), ...
    'NEDC',fullfile(cycleDir,names{3}), ...
    'WLTC_Class3b',fullfile(cycleDir,names{4}), ...
    'Statistics',fullfile(cycleDir,'Cycle_Statistics.csv'), ...
    'SourceNotes',fullfile(cycleDir,'Cycle_Data_Sources.md'));
end
