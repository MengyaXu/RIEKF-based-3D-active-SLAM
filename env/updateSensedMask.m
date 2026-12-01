function sensed = updateSensedMask(sensed, pose, range, env, planningState, fovCfg)
%UPDATESENSEDMASK Evaluation-only record of which planning-grid voxels have been seen.
%   A voxel is marked sensed once its centre lies within the sensor range and field
%   of view of the TRUE pose with an unobstructed line of sight (raw occupancy, no
%   robot-radius inflation). Marks are never removed. Unlike the planning map
%   (updatePlanningState), a voxel first seen behind an obstacle can be marked later
%   when it becomes visible, so a complete exploration reaches explCov = 1.

p = pose(1:3, 4);
Rwb = pose(1:3, 1:3);
rMax = range(end);
cand = ~sensed & abs(planningState.gridX - p(1)) <= rMax & ...
    abs(planningState.gridY - p(2)) <= rMax & abs(planningState.gridZ - p(3)) <= rMax;
idx = find(cand);
if isempty(idx)
    return;
end
hHalf = deg2rad(0.5 * fovCfg.hFovDeg);
vHalf = deg2rad(0.5 * fovCfg.vFovDeg);
for k = idx(:)'
    c = [planningState.gridX(k); planningState.gridY(k); planningState.gridZ(k)];
    y = Rwb' * (c - p);
    if norm(y) > rMax
        continue;
    end
    if abs(atan2(y(2), y(1))) > hHalf || abs(atan2(y(3), y(1))) > vHalf
        continue;
    end
    if isSegmentFree(p, c, env, 0)
        sensed(k) = true;
    end
end
end
