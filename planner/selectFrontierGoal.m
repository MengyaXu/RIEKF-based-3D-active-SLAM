function [goal, goalID, scoreBest, debugOut] = selectFrontierGoal(planningState, robotPos, planningCfg)
%SELECTFRONTIERGOAL_V2 Detect and score frontiers for 2D/3D planning.

goal = [];
goalID = [];
scoreBest = [];
debugOut = struct('numFrontier', 0, 'numDeferredFrontier', 0);

mapState = planningState.mapState;
freeMask = mapState == 1;
unknownMask = mapState == 0;
if ~isfield(planningCfg, 'minFrontierFreeNeighbors')
    planningCfg.minFrontierFreeNeighbors = 2;
end

if strcmpi(planningCfg.mode, '2d')
    zSel = planningCfg.zLayer;
    freeMask2 = freeMask(:, :, zSel);
    unknownMask2 = unknownMask(:, :, zSel);
    frontier2 = freeMask2 & conv2(double(unknownMask2), [0 1 0; 1 0 1; 0 1 0], 'same') > 0;
    [fx, fy] = find(frontier2);
    fz = zSel * ones(size(fx));
else
    K = zeros(3, 3, 3);
    K(2,2,1) = 1; K(2,2,3) = 1;
    K(2,1,2) = 1; K(2,3,2) = 1;
    K(1,2,2) = 1; K(3,2,2) = 1;
    frontier3 = freeMask & convn(double(unknownMask), K, 'same') > 0;
    [fx, fy, fz] = ind2sub(size(frontier3), find(frontier3));
end

% Filter 0: frontier voxels that were reached as goals K times and are still unresolved
% (e.g. directly above or below the robot with a narrow vertical FOV) are blacklisted.
% The caller appends the linear index of every reached goal to frontierReached.
if isfield(planningState, 'frontierReached') && ~isempty(planningState.frontierReached)
    K = 3;
    [ids, ~, j] = unique(planningState.frontierReached);
    blacklist = ids(accumarray(j(:), 1) >= K);
    keep = ~ismember(sub2ind(size(mapState), fx(:), fy(:), fz(:)), blacklist);
    fx = fx(keep); fy = fy(keep); fz = fz(keep);
end

if isempty(fx)
    return;
end

% % Filter 1: candidate should have enough free neighbors.
% keep = false(size(fx));
% for i = 1:numel(fx)
%     keep(i) = countFreeNeighborsSameLayer4(freeMask, [fx(i); fy(i); fz(i)]) >= planningCfg.minFrontierFreeNeighbors;
% end
% fx = fx(keep); fy = fy(keep); fz = fz(keep);
% if isempty(fx)
%     return;
% end

% Filter 2: candidate must be connected to robot through free space.
robotPos = robotPos(:);
if numel(robotPos) < 3
    error('robotPos must contain at least 3 elements.');
end
robotPos = robotPos(1:3);
[robotId, okStart] = nearestGridId(robotPos, planningState, planningCfg);
gridDist = [];
if okStart
    [reachableMask, gridDist] = reachableFreeMask(freeMask, robotId, planningCfg.mode);
    linFront = sub2ind(size(freeMask), fx, fy, fz);
    isReachable = reachableMask(linFront);
    fx = fx(isReachable); fy = fy(isReachable); fz = fz(isReachable);
    if isempty(fx)
        return;
    end
end

% Recovery exclusions are temporary and do not change map occupancy.
if isfield(planningState, 'stallDeferredGoals') && ~isempty(planningState.stallDeferredGoals)
    step = 0;
    if isfield(planningState, 'navigationStep'), step = planningState.navigationStep; end
    deferred = planningState.stallDeferredGoals;
    active = deferred(deferred(:, 2) > step, 1);
    linFront = sub2ind(size(freeMask), fx(:), fy(:), fz(:));
    blocked = ismember(linFront, active);
    debugOut.numDeferredFrontier = nnz(blocked);
    fx = fx(~blocked); fy = fy(~blocked); fz = fz(~blocked);
    if isempty(fx), return; end
end

debugOut.numFrontier = numel(fx);

% Information gain around frontier.
r = planningCfg.infoRadius;
if strcmpi(planningCfg.mode, '2d')
    unknownLocal = conv2(double(unknownMask(:, :, planningCfg.zLayer)), ones(2*r+1), 'same');
    infoGain = unknownLocal(sub2ind(size(unknownLocal), fx, fy));
else
    unknownLocal = convn(double(unknownMask), ones(2*r+1, 2*r+1, 2*r+1), 'same');
    infoGain = unknownLocal(sub2ind(size(unknownLocal), fx, fy, fz));
end

frontX = reshape(planningState.goalx(fx), 1, []);
frontY = reshape(planningState.goaly(fy), 1, []);
frontZ = reshape(planningState.goalz(fz), 1, []);
frontPts = [frontX; frontY; frontZ]; % 3xN
% Navigation cost: grid path length through known-free voxels (default), or the
% straight-line distance (planningCfg.distMode = 'euclidean', previous behaviour).
if ~isfield(planningCfg, 'distMode') || isempty(planningCfg.distMode)
    planningCfg.distMode = 'path';
end
if strcmpi(planningCfg.distMode, 'path') && ~isempty(gridDist)
    res = abs(planningState.goalx(2) - planningState.goalx(1));
    distCost = reshape(gridDist(sub2ind(size(gridDist), fx, fy, fz)), 1, []) * res;
else
    distCost = sqrt(sum((frontPts - robotPos * ones(1, size(frontPts, 2))).^2, 1));
end

score = planningCfg.wInfo * normalizeSafe(infoGain) - planningCfg.wDist * normalizeSafe(distCost);
[scoreBest, idx] = max(score);

% All reachable frontier candidates (used by selectFrontierGoal_dopt).
debugOut.frontIds = [fx(:)'; fy(:)'; fz(:)'];
debugOut.frontPts = frontPts;
debugOut.score = score;
debugOut.infoGain = reshape(infoGain, 1, []);
debugOut.distCost = distCost;

goalID = [fx(idx); fy(idx); fz(idx)];
goal = [planningState.goalx(goalID(1)); planningState.goaly(goalID(2)); planningState.goalz(goalID(3))];
end

function y = normalizeSafe(x)
x = double(x(:)');
if isempty(x)
    y = x;
    return;
end
xmin = min(x);
xmax = max(x);
if abs(xmax - xmin) < eps
    y = zeros(size(x));
else
    y = (x - xmin) ./ (xmax - xmin);
end
end

function n = countFreeNeighborsSameLayer4(freeMask, id)
sx = size(freeMask, 1); sy = size(freeMask, 2); sz = size(freeMask, 3);
x = id(1); y = id(2); z = id(3);
n = 0;
% Strict filter: only same-layer 4-neighborhood (front/back/left/right).
dirs = [1 0 0; -1 0 0; 0 1 0; 0 -1 0];
for k = 1:size(dirs, 1)
    nx = x + dirs(k, 1); ny = y + dirs(k, 2); nz = z + dirs(k, 3);
    if nx >= 1 && nx <= sx && ny >= 1 && ny <= sy && nz >= 1 && nz <= sz
        n = n + freeMask(nx, ny, nz);
    end
end
end

function [id, ok] = nearestGridId(robotPos, planningState, planningCfg)
[~, ix] = min(abs(planningState.goalx - robotPos(1)));
[~, iy] = min(abs(planningState.goaly - robotPos(2)));
if strcmpi(planningCfg.mode, '2d')
    iz = planningCfg.zLayer;
else
    [~, iz] = min(abs(planningState.goalz - robotPos(3)));
end
id = [ix; iy; iz];
sz = size(planningState.mapState);
ok = ix >= 1 && ix <= sz(1) && iy >= 1 && iy <= sz(2) && iz >= 1 && iz <= sz(3);
end

function [reachable, dist] = reachableFreeMask(freeMask, startId, mode)
% Breadth-first search over free voxels; dist = number of grid steps from the start
% (Inf if unreachable), i.e. the 6-connected grid path length used by planPathGrid.
reachable = false(size(freeMask));
dist = inf(size(freeMask));
dist(startId(1), startId(2), startId(3)) = 0;
% if ~freeMask(startId(1), startId(2), startId(3))
%     return;
% end
dirs = [1 0 0; -1 0 0; 0 1 0; 0 -1 0; 0 0 1; 0 0 -1];
if strcmpi(mode, '2d')
    dirs = dirs(1:4, :);
end
sz = size(freeMask);
maxN = numel(freeMask);
q = zeros(3, maxN, 'int32');
head = 1; tail = 1;
q(:, tail) = int32(startId);
reachable(startId(1), startId(2), startId(3)) = true;

while head <= tail
    cur = q(:, head); head = head + 1;
    for k = 1:size(dirs, 1)
        nx = cur(1) + dirs(k, 1);
        ny = cur(2) + dirs(k, 2);
        nz = cur(3) + dirs(k, 3);
        if nx < 1 || nx > sz(1) || ny < 1 || ny > sz(2) || nz < 1 || nz > sz(3)
            continue;
        end
        if ~freeMask(nx, ny, nz) || reachable(nx, ny, nz)
            continue;
        end
        tail = tail + 1;
        q(:, tail) = int32([nx; ny; nz]);
        reachable(nx, ny, nz) = true;
        dist(nx, ny, nz) = dist(cur(1), cur(2), cur(3)) + 1;
    end
end
end
