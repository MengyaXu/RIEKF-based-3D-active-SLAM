function ref = explorationReference(id_f, envPlan, planningState, feature, startPos, range, robotRadius)
%EXPLORATIONREFERENCE Ground-truth reference for evaluating exploration completeness.
%   ref = explorationReference(id_f, envPlan, planningState, feature, startPos, range, robotRadius)
%
%   ref.reachable  : logical mask on the planning grid (size of planningState.mapState).
%                    A voxel is reachable if its centre is collision-free (robot radius
%                    included) and it is connected to the start voxel through
%                    collision-free straight segments between 6-neighbour centres.
%                    This is the free space a perfect explorer can visit and sense.
%   ref.observable : 1xM logical. Feature j is observable if it lies within the sensor
%                    range and line of sight of at least one reachable voxel centre.
%   The result depends only on the environment, start position, range and robot
%   radius; it is cached in env/explRef<id_f>.mat.

cacheFile = fullfile('env', sprintf('explRef%d.mat', id_f));
key = [startPos(:); range(:); robotRadius];
if exist(cacheFile, 'file') == 2
    S = load(cacheFile, 'ref');
    if isfield(S.ref, 'key') && isequal(size(S.ref.key), size(key)) && all(abs(S.ref.key - key) < 1e-9)
        ref = S.ref;
        return;
    end
end

sz = size(planningState.mapState);
gx = planningState.goalx; gy = planningState.goaly; gz = planningState.goalz;
centre = @(ix, iy, iz) [gx(ix); gy(iy); gz(iz)];

% Collision-free voxel centres (inflated by the robot radius).
if isfield(envPlan, 'occInflated')
    occUse = envPlan.occInflated;
else
    occUse = envPlan.occ;
end
freeC = false(sz);
for ix = 1:sz(1)
    for iy = 1:sz(2)
        for iz = 1:sz(3)
            c = centre(ix, iy, iz);
            ex = round((c(1) - envPlan.x(1)) / envPlan.res) + 1;
            ey = round((c(2) - envPlan.y(1)) / envPlan.res) + 1;
            ez = round((c(3) - envPlan.z(1)) / envPlan.res) + 1;
            inside = ex >= 1 && ex <= numel(envPlan.x) && ey >= 1 && ey <= numel(envPlan.y) && ...
                ez >= 1 && ez <= numel(envPlan.z);
            freeC(ix, iy, iz) = inside && ~occUse(ex, ey, ez);
        end
    end
end

% Breadth-first search from the start voxel.
[~, sx] = min(abs(gx - startPos(1)));
[~, sy] = min(abs(gy - startPos(2)));
[~, sz3] = min(abs(gz - startPos(3)));
reachable = false(sz);
reachable(sx, sy, sz3) = true;
queue = [sx; sy; sz3];
dirs = [1 0 0; -1 0 0; 0 1 0; 0 -1 0; 0 0 1; 0 0 -1]';
head = 1;
while head <= size(queue, 2)
    cur = queue(:, head); head = head + 1;
    for d = dirs
        nb = cur + d;
        if any(nb < 1) || nb(1) > sz(1) || nb(2) > sz(2) || nb(3) > sz(3)
            continue;
        end
        if reachable(nb(1), nb(2), nb(3)) || ~freeC(nb(1), nb(2), nb(3))
            continue;
        end
        if isSegmentFree(centre(cur(1), cur(2), cur(3)), centre(nb(1), nb(2), nb(3)), envPlan, robotRadius)
            reachable(nb(1), nb(2), nb(3)) = true;
            queue(:, end + 1) = nb; %#ok<AGROW>
        end
    end
end

% Observable features: in range and line of sight of some reachable voxel centre.
[rx, ry, rz] = ind2sub(sz, find(reachable));
C = [reshape(gx(rx), 1, []); reshape(gy(ry), 1, []); reshape(gz(rz), 1, [])];
M = size(feature, 2);
observable = false(1, M);
for j = 1:M
    f = feature(1:3, j);
    dist = vecnorm(C - f, 2, 1);
    cand = find(dist >= range(1) & dist <= range(2));
    [~, order] = sort(dist(cand));
    for c = cand(order)
        if canObserveFeature(facingPose(C(:, c), f), f, envPlan, range)
            observable(j) = true;
            break;
        end
    end
end

ref = struct('reachable', reachable, 'observable', observable, ...
    'nReachable', nnz(reachable), 'nObservable', nnz(observable), 'key', key);
try
    save(cacheFile, 'ref');
catch
end
end

function pose = facingPose(p, f)
% Pose at p whose x-axis points at f (so the feature is inside the front field of view).
x = (f - p) / max(norm(f - p), eps);
tmp = [0; 0; 1];
if abs(x' * tmp) > 0.95, tmp = [0; 1; 0]; end
y = cross(tmp, x); y = y / norm(y);
z = cross(x, y);
pose = [[x, y, z], p];
end
