function [camCfg, resultDir, blacklistReached, mapCfg, actionMode] = experimentCfg(opts, index_sigma)
%EXPERIMENTCFG Sensor FOVs and result folder for one run.
%   camCfg : FOV of the landmark sensor (SLAM observations and the planner's
%            prediction of visible landmarks), from opts.fovDeg.
%   mapCfg : FOV of the mapping sensor (voxel map update, frontiers, explCov),
%            from opts.mapFovDeg; defaults to camCfg (single sensor).
%   opts.fovDeg    : [hFov vFov] full landmark-sensor FOV in degrees (default [180 180])
%   opts.mapFovDeg : [hFov vFov] full mapping-sensor FOV in degrees (default = fovDeg)
%   opts.resultTag : suffix of the result folder, e.g. '_cam60' -> '4result_cam60'
%   opts.blacklistReachedGoals : blacklist a frontier goal once reached K times (default false)
%   opts.actionMode : 'unicycle' (default: translation along the new heading) or 'omni'
%                     (holonomic, yaw independent of the translation direction)
camCfg = struct('hFovDeg', 180, 'vFovDeg', 180);
tag = '';
blacklistReached = false;
mapFov = [];
actionMode = 'unicycle';
if isstruct(opts)
    if isfield(opts, 'blacklistReachedGoals') && ~isempty(opts.blacklistReachedGoals)
        blacklistReached = logical(opts.blacklistReachedGoals);
    end
    if isfield(opts, 'fovDeg') && ~isempty(opts.fovDeg)
        camCfg.hFovDeg = opts.fovDeg(1);
        camCfg.vFovDeg = opts.fovDeg(2);
    end
    if isfield(opts, 'actionMode') && ~isempty(opts.actionMode)
        actionMode = opts.actionMode;
    end
    if isfield(opts, 'mapFovDeg') && ~isempty(opts.mapFovDeg)
        mapFov = opts.mapFovDeg;
    end
    if isfield(opts, 'resultTag') && ~isempty(opts.resultTag)
        tag = opts.resultTag;
    end
end
if isempty(mapFov)
    mapCfg = camCfg;
else
    mapCfg = struct('hFovDeg', mapFov(1), 'vFovDeg', mapFov(2));
end
resultDir = sprintf('%dresult%s', index_sigma, tag);
end
