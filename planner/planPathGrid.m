function goals = planPathGrid(planningState, startPos, goalID, planningCfg, explore)
%PLANPATHGRID_V2 A* path planning in selectable 2D layer or full 3D grid.

mapState = planningState.mapState;
[startID, okStart] = worldToGrid(startPos, planningState, planningCfg);
if ~okStart || isempty(goalID)
    goals = [];
    return;
end

if strcmpi(planningCfg.mode, '2d')
    z = planningCfg.zLayer;
    occ2 = mapState(:, :, z) ~= 1; % unknown and occupied are blocked
    occ2(goalID(1), goalID(2)) = false;
    [path2, ok] = astar2d(occ2, startID(1:2), goalID(1:2));
    if ~ok
        goals = [];
        return;
    end
    path2 = keepTurningPoints(path2);
    goals = [planningState.goalx(path2(1, :)); planningState.goaly(path2(2, :)); planningState.goalz(z * ones(1, size(path2, 2)))];
else
    occ3 = mapState ~= 1;
    occ3(goalID(1), goalID(2), goalID(3)) = false;
    [path3, ok] = astar3d(occ3, startID, goalID);
    if ~ok
        goals = [];
        return;
    end
    path3 = keepTurningPoints(path3);
    goals = [planningState.goalx(path3(1, :)); planningState.goaly(path3(2, :)); planningState.goalz(path3(3, :))];
end
end

function pathKeep = keepTurningPoints(pathIn)
% Keep start, turning points, and end.
if isempty(pathIn) || size(pathIn, 2) <= 2
    pathKeep = pathIn;
    return;
end
n = size(pathIn, 2);
dirs = diff(pathIn, 1, 2); % Dx(N-1)
keep = false(1, n);
keep(1) = true;
keep(end) = true;
for k = 2:n-1
    if any(dirs(:, k-1) ~= dirs(:, k))
        keep(k) = true;
    end
end
pathKeep = pathIn(:, keep);
end

function [id, ok] = worldToGrid(pos, planningState, planningCfg)
[~, ix] = min(abs(planningState.goalx - pos(1)));
[~, iy] = min(abs(planningState.goaly - pos(2)));
if strcmpi(planningCfg.mode, '2d')
    iz = planningCfg.zLayer;
else
    [~, iz] = min(abs(planningState.goalz - pos(3)));
end
id = [ix; iy; iz];
sz = size(planningState.mapState);
ok = ix >= 1 && ix <= sz(1) && iy >= 1 && iy <= sz(2) && iz >= 1 && iz <= sz(3);
end

function [path, ok] = astar2d(occ, startXY, goalXY)
sz = size(occ);
n = prod(sz);
startLin = sub2ind(sz, startXY(1), startXY(2));
goalLin = sub2ind(sz, goalXY(1), goalXY(2));

g = inf(n, 1); f = inf(n, 1);
came = zeros(n, 1, 'uint32');
open = false(n, 1);
closed = false(n, 1);
g(startLin) = 0;
f(startLin) = h2(startXY, goalXY);
open(startLin) = true;

dirs = [1 0; -1 0; 0 1; 0 -1];
ok = false;

while any(open)
    idxOpen = find(open);
    [~, k] = min(f(idxOpen));
    cur = idxOpen(k);
    if cur == goalLin
        ok = true;
        break;
    end
    open(cur) = false;
    closed(cur) = true;
    [cx, cy] = ind2sub(sz, cur);
    for d = 1:4
        nx = cx + dirs(d, 1); ny = cy + dirs(d, 2);
        if nx < 1 || nx > sz(1) || ny < 1 || ny > sz(2) || occ(nx, ny)
            continue;
        end
        nb = sub2ind(sz, nx, ny);
        if closed(nb)
            continue;
        end
        tg = g(cur) + 1;
        if ~open(nb) || tg < g(nb)
            came(nb) = uint32(cur);
            g(nb) = tg;
            f(nb) = tg + h2([nx; ny], goalXY);
            open(nb) = true;
        end
    end
end

if ~ok
    path = [];
    return;
end

pathLin = goalLin;
while pathLin(1) ~= startLin
    pathLin = [double(came(pathLin(1))); pathLin]; %#ok<AGROW>
end
[px, py] = ind2sub(sz, pathLin);
path = [px'; py'];
end

function [path, ok] = astar3d(occ, startID, goalID)
sz = size(occ);
n = prod(sz);
startLin = sub2ind(sz, startID(1), startID(2), startID(3));
goalLin = sub2ind(sz, goalID(1), goalID(2), goalID(3));

g = inf(n, 1); f = inf(n, 1);
came = zeros(n, 1, 'uint32');
open = false(n, 1);
closed = false(n, 1);
g(startLin) = 0;
f(startLin) = h3(startID, goalID);
open(startLin) = true;

dirs = [1 0 0; -1 0 0; 0 1 0; 0 -1 0; 0 0 1; 0 0 -1];
ok = false;

while any(open)
    idxOpen = find(open);
    [~, k] = min(f(idxOpen));
    cur = idxOpen(k);
    if cur == goalLin
        ok = true;
        break;
    end
    open(cur) = false;
    closed(cur) = true;
    [cx, cy, cz] = ind2sub(sz, cur);
    for d = 1:6
        nx = cx + dirs(d, 1); ny = cy + dirs(d, 2); nz = cz + dirs(d, 3);
        if nx < 1 || nx > sz(1) || ny < 1 || ny > sz(2) || nz < 1 || nz > sz(3) || occ(nx, ny, nz)
            continue;
        end
        nb = sub2ind(sz, nx, ny, nz);
        if closed(nb)
            continue;
        end
        tg = g(cur) + 1;
        if ~open(nb) || tg < g(nb)
            came(nb) = uint32(cur);
            g(nb) = tg;
            f(nb) = tg + h3([nx; ny; nz], goalID);
            open(nb) = true;
        end
    end
end

if ~ok
    path = [];
    return;
end

pathLin = goalLin;
while pathLin(1) ~= startLin
    pathLin = [double(came(pathLin(1))); pathLin]; %#ok<AGROW>
end
[px, py, pz] = ind2sub(sz, pathLin);
path = [px'; py'; pz'];
end

function d = h2(a, b)
d = abs(a(1) - b(1)) + abs(a(2) - b(2));
end

function d = h3(a, b)
d = abs(a(1) - b(1)) + abs(a(2) - b(2)) + abs(a(3) - b(3));
end
