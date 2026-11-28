function cycle = Load_Drive_Cycle(filePath)
%LOAD_DRIVE_CYCLE Read a CSV with time_s and speed_kmh columns.
T = readtable(filePath, 'VariableNamingRule','preserve');
names = lower(string(T.Properties.VariableNames));
it = find(names == "time_s",1);
iv = find(names == "speed_kmh",1);
if isempty(it) || isempty(iv)
    error('Cycle CSV must contain columns named time_s and speed_kmh.');
end
t = double(T{:,it});
v = double(T{:,iv});
if isempty(t) || numel(t) ~= numel(v) || any(~isfinite(t)) || any(~isfinite(v))
    error('Cycle columns must be equal-length, nonempty, finite numeric vectors.');
end
if any(diff(t) <= 0) || any(v < 0)
    error('Cycle time_s must increase strictly and speed_kmh must be nonnegative.');
end
t = t - t(1);
% Integrate the supplied speed trace with the trapezoidal rule. This is
% the distance represented by the sampled data, not a rounded cycle label.
distance_km = trapz(t, v/3.6) / 1000;
cycle = struct('time_s',t(:),'speed_kmh',v(:), ...
    'distance_km',distance_km,'name',char(filePath));
end
