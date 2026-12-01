function planningState = updatePlanningState(planningState, pose, range, env, planningCfg, poseTrue)
%UPDATEPLANNINGSTATE_V2 Update mapState via voxel LOS checks.
% Incremental strategy: only evaluate unknown cells in current sensor dirty region.
%
% pose     : 3x4/4x4 pose used to REGISTER the scan into the map (the SLAM estimate).
% poseTrue : (optional) 3x4/4x4 true pose used to SIMULATE the depth sensing.
%            A voxel centre g is expressed in the sensor frame with the estimated
%            pose, y = R_est'*(g - p_est); the corresponding physical point
%            g_true = R_true*y + p_true is ray-cast from p_true in the true env.
%            Hence localization error makes the map inconsistent, as on a real robot.
%            If omitted, poseTrue = pose (old behaviour).

if nargin < 6 || isempty(poseTrue)
    poseTrue = pose;
end
Rtrue = poseTrue(1:3, 1:3);
pTrue = poseTrue(1:3, 4);

mapState = planningState.mapState;
unknownMask = (mapState == 0);
if ~any(unknownMask(:))
    planningState.lastDirtyCount = 0;
    planningState.mapState = mapState;
    return;
end

sensorMax = range(2);
sensorMax2 = sensorMax * sensorMax;
p = pose(:, 4);
fovCfg = [];
if isfield(planningCfg, 'fovCfg')
    fovCfg = planningCfg.fovCfg;
elseif isfield(env, 'sensorFov')
    fovCfg = env.sensorFov;
end

% Axis-aligned dirty box from current sensor range.
dirtyMask = unknownMask & ...
            abs(planningState.gridX - p(1)) <= sensorMax & ...
            abs(planningState.gridY - p(2)) <= sensorMax & ...
            abs(planningState.gridZ - p(3)) <= sensorMax;

% Optional 2D planning layer: only update selected z layer.
if isfield(planningCfg, 'mode') && strcmpi(planningCfg.mode, '2d')
    zLayer = planningCfg.zLayer;
    layerMask = false(size(mapState));
    layerMask(:, :, zLayer) = true;
    dirtyMask = dirtyMask & layerMask;
end

[ix, iy, iz] = ind2sub(size(mapState), find(dirtyMask));
planningState.lastDirtyCount = numel(ix);
if isempty(ix)
    planningState.mapState = mapState;
    return;
end

Rwb = pose(1:3, 1:3);
useHFov = false;
useVFov = false;
hHalf = 0;
vHalf = 0;
if ~isempty(fovCfg)
    if isfield(fovCfg, 'hFovDeg') && ~isempty(fovCfg.hFovDeg)
        useHFov = true;
        hHalf = deg2rad(0.5 * fovCfg.hFovDeg);
    end
    if isfield(fovCfg, 'vFovDeg') && ~isempty(fovCfg.vFovDeg)
        useVFov = true;
        vHalf = deg2rad(0.5 * fovCfg.vFovDeg);
    end
end

for k = 1:numel(ix)
    goal = [planningState.goalx(ix(k)); planningState.goaly(iy(k)); planningState.goalz(iz(k))];
    y = Rwb' * (goal - p);
    q2 = y(1) * y(1) + y(2) * y(2) + y(3) * y(3);
    % Map update has no near-range blind zone:
    % any voxel within max range and configured FOV can be updated.
    inFov = true;
    if useHFov
        az = atan2(y(2), y(1));
        inFov = inFov && (abs(az) <= hHalf);
    end
    if inFov && useVFov
        el = atan2(y(3), y(1));
        inFov = inFov && (abs(el) <= vHalf);
    end

    if q2 <= sensorMax2 && inFov
        goalTrue = Rtrue * y + pTrue;
        if isSegmentFree(pTrue, goalTrue, env, planningCfg.robotRadius)
            mapState(ix(k), iy(k), iz(k)) = int8(1);
        else
            % Hard constraint: never downgrade a confirmed free voxel to occupied.
            % if mapState(ix(k), iy(k), iz(k)) ~= int8(1)
                mapState(ix(k), iy(k), iz(k)) = int8(-1);
            % end
        end
    end
end

% Always mark the robot's current voxel as free.
[~, ixr] = min(abs(planningState.goalx - p(1)));
[~, iyr] = min(abs(planningState.goaly - p(2)));
[~, izr] = min(abs(planningState.goalz - p(3)));
if ixr >= 1 && ixr <= size(mapState, 1) && ...
   iyr >= 1 && iyr <= size(mapState, 2) && ...
   izr >= 1 && izr <= size(mapState, 3)
    mapState(ixr, iyr, izr) = int8(1);
end

planningState.mapState = mapState;
end
