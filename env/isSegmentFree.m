function isFree = isSegmentFree(p0, p1, envOrId, robotRadius)
%ISSEGMENTFREE3 Check collision-free line segment in voxel map.
%   isFree = isSegmentFree3(p0, p1)
%   isFree = isSegmentFree3(p0, p1, id_f)
%   isFree = isSegmentFree3(p0, p1, envStruct)
%   isFree = isSegmentFree3(p0, p1, envOrId, robotRadius)

if nargin < 3 || isempty(envOrId)
    envOrId = 3;
end
if nargin < 4
    robotRadius = [];
end

if isstruct(envOrId)
    env = envOrId;
else
    S = load(fullfile('env', ['envVoxel' num2str(envOrId) '.mat']), 'env');
    env = S.env;
end

p0 = reshape(p0, 3, 1);
p1 = reshape(p1, 3, 1);
isFree = false;
occUse = env.occ;

if isempty(robotRadius)
    if isfield(env, 'occInflated')
        occUse = env.occInflated;
    end
elseif robotRadius > 0
    inflateVox = ceil(robotRadius / env.res);
    if isfield(env, 'occInflated') && isfield(env, 'inflateVox') && env.inflateVox == inflateVox
        occUse = env.occInflated;
    else
        kernel = true(2 * inflateVox + 1, 2 * inflateVox + 1, 2 * inflateVox + 1);
        occUse = convn(double(env.occ), double(kernel), 'same') > 0;
    end
end

if ~isInsideWorld(p0, env) || ~isInsideWorld(p1, env)
    return;
end

dirVec = p1 - p0;
dist = norm(dirVec);
if dist < eps
    isFree = true;
    return;
end

step = 0.5 * env.res;
t = 0:step:dist;
if t(end) ~= dist
    t = [t, dist];
end
unitDir = dirVec / dist;

% Include endpoints: previously only k=2:end-1 skipped destination voxel checks.
for k = 1:numel(t)
    pt = p0 + t(k) * unitDir;
    [ix, iy, iz, ok] = pointToIndex(pt, env);
    if ~ok || occUse(ix, iy, iz)
        return;
    end
end

isFree = true;
end

function inside = isInsideWorld(pt, env)
inside = pt(1) >= env.x(1) && pt(1) <= env.x(end) && ...
         pt(2) >= env.y(1) && pt(2) <= env.y(end) && ...
         pt(3) >= env.z(1) && pt(3) <= env.z(end);
end

function [ix, iy, iz, ok] = pointToIndex(pt, env)
ix = round((pt(1) - env.x(1)) / env.res) + 1;
iy = round((pt(2) - env.y(1)) / env.res) + 1;
iz = round((pt(3) - env.z(1)) / env.res) + 1;
ok = ix >= 1 && ix <= numel(env.x) && ...
     iy >= 1 && iy <= numel(env.y) && ...
     iz >= 1 && iz <= numel(env.z);
end
