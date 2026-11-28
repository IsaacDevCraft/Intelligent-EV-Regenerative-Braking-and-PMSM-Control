function [eta, wasClamped] = Motor_Efficiency(speedRpm, torqueNm, P)
%MOTOR_EFFICIENCY Bilinear lookup of the Li et al. Fig. 2 efficiency map.
% Torque follows the published sign convention: positive motoring, negative
% generating. The source is a visual digitization, not raw motor test data.
if nargin < 3 || isempty(P)
    P = EV_Parameters(); %#ok<NASGU>
end
persistent speedAxis torqueAxis interpolateEfficiency
if isempty(interpolateEfficiency)
    thisDir = fileparts(mfilename('fullpath'));
    mapFile = fullfile(thisDir,'Motor_Efficiency_Map.csv');
    if ~isfile(mapFile)
        error('Motor efficiency map not found: %s',mapFile);
    end
    T = readtable(mapFile,'TextType','string');
    speedAxis = unique(T.speed_rpm,'sorted')';
    torqueAxis = unique(T.torque_Nm,'sorted');
    etaGrid = nan(numel(torqueAxis),numel(speedAxis));
    [~,ix] = ismember(T.speed_rpm,speedAxis);
    [~,iy] = ismember(T.torque_Nm,torqueAxis);
    idx = sub2ind(size(etaGrid),iy,ix);
    etaGrid(idx) = T.efficiency;
    if any(~isfinite(etaGrid),'all')
        error('Efficiency map grid contains missing or non-finite values.');
    end
    interpolateEfficiency = griddedInterpolant({torqueAxis(:),speedAxis(:)},etaGrid,'linear','none');
end
speedInput = speedRpm;
torqueInput = torqueNm;
speedRpm = min(max(speedRpm,speedAxis(1)),speedAxis(end));
torqueNm = min(max(torqueNm,torqueAxis(1)),torqueAxis(end));
wasClamped = (speedRpm ~= speedInput) | (torqueNm ~= torqueInput);
eta = interpolateEfficiency(torqueNm,speedRpm);
eta = min(max(eta,0.55),0.95);
end
