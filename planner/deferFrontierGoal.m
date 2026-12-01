function planningState = deferFrontierGoal(planningState, goalID, step, cooldown)
%DEFERFRONTIERGOAL Temporarily exclude a stalled destination, without altering the map.
id=goalID(:); sz=size(planningState.mapState);sz(end+1:3)=1;
assert(numel(id)==3&&all(isfinite(id))&&all(id>=1)&&all(id<=sz(1:3)')&&all(id==fix(id)), ...
    'deferFrontierGoal:goalID','Invalid goal voxel ID.');
linear=sub2ind(sz,id(1),id(2),id(3));
pending=zeros(0,2);
if isfield(planningState,'stallDeferredGoals'), pending=planningState.stallDeferredGoals; end
pending=pending(pending(:,2)>step & pending(:,1)~=linear,:);
planningState.stallDeferredGoals=[pending;linear,step+cooldown];
planningState.navigationStep=step;
end
