function [vBest, debugInfo] = getV_EKF_v2(x, P, Q, goal, explore, range, env, sigma_r, vis_feat, M, planningState, robotRadius, poseTrue)
%GETV_EKF_V2 Same as getV_EKF, but collision uses **true** pose; goal ordering uses **estimate** x (same split as getV_RIEKF_v2).
%   Scoring still uses estimate x for EKF predict/update trace(P).

debugInfo = struct('nSampled', 0, 'nReachable', 0, 'nShortlist', 0, ...
                   'shortRatioUsed', 0.20, 'stuckCount', 0, 'distNow', NaN, 'distNext', NaN);
vBest = [0; 0; pi/6; 0; 0; 0];
persistent prevGoal_xy prevDist_xy stuckCount
if isempty(stuckCount), stuckCount = 0; end
if nargin < 11
    planningState = [];
end
if nargin < 12 || isempty(robotRadius)
    robotRadius = [];
end
if nargin < 13 || isempty(poseTrue)
    error('getV_EKF_v2:MissingPose', 'poseTrue must be a non-empty 4x4 SE(3) matrix.');
end

Rt = poseTrue(1:3, 1:3);
pt = poseTrue(1:3, 4);
xR = x(1:3, 1:3);
xp = x(:, 4);

if isempty(goal)
    return;
end

if isstruct(env) && isfield(env, 'actionMode') && strcmpi(env.actionMode, 'omni')
    % Holonomic multirotor-like action set (see omniActions).
    [V, XrPose, XrEst] = omniActions(Rt, pt, xR, xp);
    n = size(V, 2);
else
rr = 0;
rp = 0;
ry = -pi/3:pi/6:pi/3;
dx = 0:0.4:0.8;
dy = 0;
dz = -0.1:0.1:0.1;

V = zeros(6, numel(rr) * numel(rp) * numel(ry) * numel(dx) * numel(dy) * numel(dz));
XrPose = zeros(3, size(V, 2));
XrEst = zeros(3, size(V, 2));
n = 0;
for ir = 1:numel(rr)
    for ip = 1:numel(rp)
        for iy = 1:numel(ry)
            ru = eul2rotm([ry(iy), rp(ip), rr(ir)]);
            for ix = 1:numel(dx)
                for iy2 = 1:numel(dy)
                    for iz = 1:numel(dz)
                        vxyz = ru * [dx(ix); dy(iy2); dz(iz)];
                        u = [rr(ir); rp(ip); ry(iy); vxyz];
                        % u = [rr(ir); rp(ip); ry(iy); dx(ix); dy(iy2); dz(iz)];
                        if sum(abs(u)) < eps
                            continue;
                        end
                        n = n + 1;
                        V(:, n) = u;
                        XrPose(:, n) = Rt * u(4:6) + pt;
                        XrEst(:, n) = xR * u(4:6) + xp;
                    end
                end
            end
        end
    end
end

V = V(:, 1:n);
XrPose = XrPose(:, 1:n);
XrEst = XrEst(:, 1:n);
end
debugInfo.nSampled = n;
if n == 0
    return;
end

ok = false(1, n);
for k = 1:n
    ok(k) = isSegmentFree(pt, XrPose(:, k), env, robotRadius);
end
V = V(:, ok);
XrEst = XrEst(:, ok);
debugInfo.nReachable = size(V, 2);
if isempty(V)
    return;
end

minMoveNorm = 1e-3;
moveMask = vecnorm(V(4:6, :), 2, 1) > minMoveNorm;
if any(moveMask)
    V = V(:, moveMask);
    XrEst = XrEst(:, moveMask);
end

dGoal2 = sum((XrEst - goal).^2, 1);
[~, order] = sort(dGoal2, 'ascend');
distNow = norm(xp(1:2) - goal(1:2));
debugInfo.distNow = distNow;

if explore == 1
    vBest = V(:, pickFacingGoal(V, XrEst, order, xR, goal, env));
    debugInfo.nShortlist = 1;
    debugInfo.shortRatioUsed = 1.0;
    return;
end

baseRatio = 0.20;
minRatio = 0.02;
stallSteps = 3;
shrinkPerStep = 0.6;
progressEps = 0.02;

goalXY = goal(1:2);
if isempty(prevGoal_xy) || norm(goalXY - prevGoal_xy) > 0.5
    stuckCount = 0;
    prevDist_xy = distNow;
end
shortRatio = baseRatio;
if stuckCount >= stallSteps
    shortRatio = max(minRatio, baseRatio * shrinkPerStep^(stuckCount - stallSteps + 1));
end

shortN = max(1, ceil(shortRatio * numel(order)));
shortIds = order(1:shortN);
debugInfo.nShortlist = shortN;
debugInfo.shortRatioUsed = shortRatio;
debugInfo.stuckCount = stuckCount;

bestObj = inf;
anyObsCandidate = false;
for ii = 1:numel(shortIds)
    u = V(:, shortIds(ii));
    [obj, hasObs] = scoreTraceAfterVirtualUpdateEKF(u, x, P, Q, range, env, sigma_r, vis_feat, M, planningState);
    anyObsCandidate = anyObsCandidate || hasObs;
    if obj < bestObj
        bestObj = obj;
        vBest = u;
    end
end

if ~anyObsCandidate
    vBest = V(:, pickFacingGoal(V, XrEst, shortIds, xR, goal, env));
end

xNext = xR * vBest(4:6) + xp;
distNext = norm(xNext(1:2) - goal(1:2));
debugInfo.distNext = distNext;
if (distNow - distNext) <= progressEps
    stuckCount = stuckCount + 1;
else
    stuckCount = 0;
end
prevGoal_xy = goalXY;
prevDist_xy = distNext;
debugInfo.stuckCount = stuckCount;
end

function [obj, hasObs] = scoreTraceAfterVirtualUpdateEKF(u, x, P, Q, range, env, sigma_r, vis_feat, M, planningState)
[P_pre, x_pre] = predict(2, u, Q, P, x, zeros(6, 1));
hasObs = false;

if isempty(vis_feat)
    obj = trace(P_pre);
    return;
end

visble = zeros(1, M);
rot = x_pre(1:3, 1:3);
featPosKnown = x_pre(:, 5:end);
if ~isempty(planningState)
    visMaskKnown = canObserveInPlanningMapBatch([rot, x_pre(:, 4)], featPosKnown, planningState, range, env);
else
    [visMaskKnown, ~] = canObserveFeatureBatch([rot, x_pre(:, 4)], featPosKnown, env, range);
end

z = [];
z_est = [];
H_feat = cell(1, M);
k = 0;
for ii = 1:numel(vis_feat)
    if ~visMaskKnown(ii)
        continue;
    end
    delta = featPosKnown(:, ii) - x_pre(:, 4);
    y = rot' * delta;
    q = norm(y);
    if q < range(1)
        continue;
    end
    jFeat = vis_feat(ii);
    visble(jFeat) = 1;
    k = k + 1;
    z = [z; y]; %#ok<AGROW>
    z_est = [z_est; y]; %#ok<AGROW>
    H_feat{1, jFeat} = [rot' * skew(delta), -rot', rot'];
end

if k == 0
    obj = trace(P_pre);
    return;
end
hasObs = true;

sigma_feat2 = [sigma_r^2; sigma_r^2; sigma_r^2];
N_ = sparse(diag(repmat(sigma_feat2, k, 1)));
[K, H] = KF_gain(P_pre, N_, visble, M, H_feat, 1, vis_feat);
[~, P_post] = KF_update(x_pre, K, z, H, P_pre, z_est, [], sigma_feat2);
obj = trace(P_post);
end

function visMask = canObserveInPlanningMapBatch(pose, featPos, planningState, range, env)
if isempty(featPos)
    visMask = false(1, 0);
    return;
end
if numel(range) == 1
    rangeVec = [0, range];
else
    rangeVec = range(:)';
end
visMask = false(1, size(featPos, 2));
Rwb = pose(1:3, 1:3);
p = pose(:, 4);
for i = 1:size(featPos, 2)
    d = featPos(:, i) - p;
    dist = norm(d);
    if dist < rangeVec(1) || dist > rangeVec(2)
        continue;
    end
    local = Rwb' * d;
    if local(1) <= 0
        continue;
    end
    if nargin >= 5 && ~fovContains(local, env)   % landmark-sensor FOV (no-op for 180x180)
        continue;
    end
    if isSegmentFreeInMapState(p, featPos(:, i), planningState)
        visMask(i) = true;
    end
end
end

function ok = isSegmentFreeInMapState(p0, p1, planningState)
ok = false;
dir = p1 - p0;
dist = norm(dir);
if dist < eps
    ok = true;
    return;
end
mapState = planningState.mapState;
dx = abs(planningState.goalx(2) - planningState.goalx(1));
dy = abs(planningState.goaly(2) - planningState.goaly(1));
dz = abs(planningState.goalz(2) - planningState.goalz(1));
step = 0.5 * min([dx, dy, dz]);
t = 0:step:dist;
if t(end) ~= dist
    t = [t, dist];
end
udir = dir / dist;
for k = 2:numel(t)-1
    pt = p0 + t(k) * udir;
    [ix, iy, iz, in] = worldToPlanningIndex(pt, planningState);
    if ~in
        return;
    end
    if mapState(ix, iy, iz) == -1
        return;
    end
end
ok = true;
end

function [ix, iy, iz, inside] = worldToPlanningIndex(pt, planningState)
[~, ix] = min(abs(planningState.goalx - pt(1)));
[~, iy] = min(abs(planningState.goaly - pt(2)));
[~, iz] = min(abs(planningState.goalz - pt(3)));
sz = size(planningState.mapState);
inside = ix >= 1 && ix <= sz(1) && iy >= 1 && iy <= sz(2) && iz >= 1 && iz <= sz(3);
end
