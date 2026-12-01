function vis = canObserveFeature(p, f, envOrId, range, fovCfg)
%CANOBSERVEFEATURE3 Check whether feature position f is observable from pose p.
%   vis = canObserveFeature3(p, f)
%   vis = canObserveFeature3(p, f, id_f)
%   vis = canObserveFeature3(p, f, envStruct)
%   vis = canObserveFeature3(p, f, envOrId, rangeMax)
%   vis = canObserveFeature3(p, f, envOrId, rangeMax, fovCfg)
%
%   Inputs:
%       p       - robot pose (supports [x;y;z], [x y z], 3x4/4x4 T, or
%                 [r p y x y z] style state vector used in this project)
%       f       - feature 3D position, [x;y;z] or [x y z]
%       envOrId - (optional) env struct or environment id_f (default 3)
%       range   - (optional) [rMin rMax] or scalar rMax
%       fovCfg  - (optional) struct with fields:
%                 .hFovDeg (horizontal full FOV in deg)
%                 .vFovDeg (vertical full FOV in deg)
%
%   Rule:
%       1) line-of-sight must not pass occupied voxels in env.occ
%       2) if orientation is available, feature must be in front (local x > 0)
%       3) if rangeMax is given, distance must be <= rangeMax

if nargin < 3 || isempty(envOrId)
    envOrId = 3;
end

if nargin < 4
    range = [];
end
if nargin < 5
    fovCfg = [];
end

[pos, Rwb] = parsePose(p);
f = reshape(f, 3, 1);

% Load env according to getFeature3 naming.
if isstruct(envOrId)
    env = envOrId;
else
    id_f = envOrId;
    S = load(fullfile('env', ['envVoxel' num2str(id_f) '.mat']), 'env');
    env = S.env;
end

if isempty(fovCfg) && isstruct(env) && isfield(env, 'sensorFov')
    fovCfg = env.sensorFov;
end

vis = 0;
dirVec = f - pos;
dist = norm(dirVec);

if dist < eps
    return;
end

rangeVec = normalizeRange(range);
if ~isempty(rangeVec) && (dist < rangeVec(1) || dist > rangeVec(2))
    return;
end

% Keep same "in front of camera" convention as planner/newMap.m (local x > 0).
if ~isempty(Rwb)
    local = Rwb' * dirVec;
    if local(1) <= 0
        return;
    end
    if ~isempty(fovCfg)
        az = atan2(local(2), local(1)); % yaw-like angle
        el = atan2(local(3), local(1)); % pitch-like angle
        if isfield(fovCfg, 'hFovDeg') && ~isempty(fovCfg.hFovDeg)
            if abs(az) > deg2rad(0.5 * fovCfg.hFovDeg)
                return;
            end
        end
        if isfield(fovCfg, 'vFovDeg') && ~isempty(fovCfg.vFovDeg)
            if abs(el) > deg2rad(0.5 * fovCfg.vFovDeg)
                return;
            end
        end
    end
end

% Endpoints must be inside map bounds.
if ~isInsideWorld(pos, env) || ~isInsideWorld(f, env)
    return;
end

% Voxel ray marching with step tied to map resolution.
step = 0.5 * env.res;
t = 0:step:dist;
if t(end) ~= dist
    t = [t, dist]; %#ok<AGROW>
end

unitDir = dirVec / dist;
for k = 2:numel(t)-1
    pt = pos + t(k) * unitDir;
    [ix, iy, iz, ok] = pointToIndex(pt, env);
    if ~ok
        vis = 0;
        return;
    end
    if env.occ(ix, iy, iz)
        vis = 0;
        return;
    end
end

vis = 1;
end

function [pos, Rwb] = parsePose(p)
p = double(p);
Rwb = [];

if ismatrix(p) && (all(size(p) == [3, 4]) || all(size(p) == [4, 4]))
    Rwb = p(1:3, 1:3);
    pos = p(1:3, 4);
    return;
end

pVec = p(:);
if numel(pVec) == 3
    pos = pVec;
    return;
end

if numel(pVec) >= 6
    % Project convention: [roll pitch yaw x y z ...]
    pos = pVec(4:6);
    if exist('R', 'file') == 2
        Rwb = R(pVec(3), 'y', 0) * R(pVec(2), 'p', 0) * R(pVec(1), 'r', 0);
    end
    return;
end

error('Unsupported pose format for p.');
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

function rangeVec = normalizeRange(rangeIn)
if isempty(rangeIn)
    rangeVec = [];
    return;
end
rangeIn = rangeIn(:)';
if numel(rangeIn) == 1
    rangeVec = [0, rangeIn(1)];
else
    rangeVec = [rangeIn(1), rangeIn(2)];
end
end
