function [visMask, visIdx] = canObserveFeatureBatch(p, F, envOrId, rangeMax, fovCfg)
%CANOBSERVEFEATURE3BATCH Batch visibility check for multiple features.
%   [visMask, visIdx] = canObserveFeature3Batch(p, F)
%   [visMask, visIdx] = canObserveFeature3Batch(p, F, id_f)
%   [visMask, visIdx] = canObserveFeature3Batch(p, F, envStruct)
%   [visMask, visIdx] = canObserveFeature3Batch(p, F, envOrId, rangeMax)
%   [visMask, visIdx] = canObserveFeature3Batch(p, F, envOrId, rangeMax, fovCfg)
%
%   Inputs:
%       p       - robot pose (same formats as canObserveFeature3)
%       F       - feature set, 3xN or Nx3
%       envOrId - (optional) env struct or id_f, default 3
%       rangeMax- (optional) max observable distance
%
%   Outputs:
%       visMask - 1xN logical visibility mask
%       visIdx  - indices of visible features in F

if nargin < 3 || isempty(envOrId)
    envOrId = 3;
end

if nargin < 4
    rangeMax = [];
end
if nargin < 5
    fovCfg = [];
end

if isempty(F)
    visMask = false(1, 0);
    visIdx = [];
    return;
end

if size(F, 1) ~= 3 && size(F, 2) == 3
    F = F.';
end

if size(F, 1) ~= 3
    error('F must be 3xN or Nx3.');
end

if isstruct(envOrId)
    env = envOrId;
else
    S = load(fullfile('env', ['envVoxel' num2str(envOrId) '.mat']), 'env');
    env = S.env;
end

n = size(F, 2);
visMask = false(1, n);
for i = 1:n
    visMask(i) = canObserveFeature(p, F(:, i), env, rangeMax, fovCfg);
end
visIdx = find(visMask);
end
