function occupied = isFrontierGoalOccupied(planningState, goalID)
%ISFRONTIERGOALOCCUPIED Check the active destination in the estimated map.
% Uses the saved voxel ID, not the robot pose or ground-truth environment.
% Empty goal = no active destination. Free/unknown goals are not rejected by
% this narrowly scoped check. Map convention: -1 occupied, 0 unknown, 1 free.
occupied = false;
if isempty(goalID), return; end
id = goalID(:);
sz = size(planningState.mapState); sz(end+1:3) = 1;
assert(numel(id)==3 && all(isfinite(id)) && all(id==fix(id)) && ...
    all(id>=1) && all(id<=sz(1:3)'), ...
    'isFrontierGoalOccupied:goalID','Active goalID must be a valid 3D voxel index.');
occupied = planningState.mapState(id(1),id(2),id(3)) == -1;
end
