function [state, stalled] = updateNavigationProgress(state, position, subgoal, goalID, navCfg, cfg, countStep)
%UPDATENAVIGATIONPROGRESS Monitor achieved estimated-position progress, not predictions.
% countStep=true: observe the result of a normal navigation action.
% countStep=false: initialise a new waypoint without consuming a navigation step.
% Caller skips observations for prescribed goal sweeps and fixed-control replay.
stalled=false;
if ~cfg.stallEnabled || isempty(goalID) || isempty(subgoal)
    state=[]; return;
end
p=position(:); g=subgoal(:); id=goalID(:);
dxy=norm(p(1:2)-g(1:2)); dz=abs(p(3)-g(3));
if navCfg.require3D, distance=norm(p(1:3)-g(1:3)); else, distance=dxy; end
same=~isempty(state)&&isequal(state.goalID,id)&&isequal(state.subgoal,g);
if ~same
    state=struct('goalID',id,'subgoal',g,'referenceDistance',distance, ...
        'bestDistance',distance,'noProgressSteps',0);
    return;
end
reached=dxy<=navCfg.reachXY && (~navCfg.require3D || dz<=navCfg.reachZ);
if reached
    state.referenceDistance=distance; state.bestDistance=distance;
    state.noProgressSteps=0; return;
end
if ~countStep, return; end
state.bestDistance=min(state.bestDistance,distance);
if state.referenceDistance-state.bestDistance >= cfg.stallProgressThreshold-1e-10
    state.referenceDistance=state.bestDistance;
    state.noProgressSteps=0;
else
    state.noProgressSteps=state.noProgressSteps+1;
end
stalled=state.noProgressSteps>=cfg.stallMaxSteps;
end
