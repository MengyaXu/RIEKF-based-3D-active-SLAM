function id = pickFacingGoal(V, XrEst, ids, xR, goal, env)
%PICKFACINGGOAL Candidate chosen by the goal-driven rule (baselines, and the fallback
%   of the uncertainty-aware planner): the first of ids (sorted by distance to goal).
%   With omnidirectional actions several yaw increments reach the same position; the
%   tie is broken by the heading that faces the goal after the move (conventional
%   "look where you go" behaviour). Default action set: unchanged (ids(1)).
id = ids(1);
if ~(isstruct(env) && isfield(env, 'actionMode') && strcmpi(env.actionMode, 'omni'))
    return;
end
d = sum((XrEst(:, ids) - goal).^2, 1);
tie = ids(abs(d - d(1)) < 1e-9);
best = inf;
for k = tie
    h = xR * [cos(V(3, k)); sin(V(3, k)); 0];   % body x-axis after the yaw increment
    g = goal - XrEst(:, k);
    h(3) = 0; g(3) = 0;
    if norm(g) < 1e-6 || norm(h) < 1e-6
        ang = abs(V(3, k));
    else
        ang = acos(max(-1, min(1, dot(h, g) / (norm(h) * norm(g)))));
    end
    if ang < best
        best = ang;
        id = k;
    end
end
end
