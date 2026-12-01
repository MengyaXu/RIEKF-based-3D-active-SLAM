function refs = buildExplorationReferences(idfList)
%BUILDEXPLORATIONREFERENCES Pre-compute env/explRef<id>.mat before a parallel batch.
%   Uses the same start pose, sensor range, robot radius and inflation as the
%   func_* main loops, so the cached reference is reused by every run.

startPos = [1; 1.5; 0.5];
range = [0.1; 5];
robotRadius = 0.2;
refs = cell(1, numel(idfList));
for k = 1:numel(idfList)
    id_f = idfList(k);
    load(['env/envVoxel' num2str(id_f) '.mat'], 'env', 'feature', 'planningState');
    envPlan = env;
    envPlan.sensorFov = struct('hFovDeg', 180, 'vFovDeg', 180);
    inflateVox = ceil(robotRadius / env.res);
    if inflateVox > 0
        kernel = true(2 * inflateVox + 1, 2 * inflateVox + 1, 2 * inflateVox + 1);
        envPlan.occInflated = convn(double(env.occ), double(kernel), 'same') > 0;
        envPlan.inflateVox = inflateVox;
    end
    t0 = tic;
    refs{k} = explorationReference(id_f, envPlan, planningState, feature, startPos, range, robotRadius);
    fprintf('explRef env %d: %d reachable voxels, %d/%d observable features (%.1f s)\n', ...
        id_f, refs{k}.nReachable, refs{k}.nObservable, size(feature, 2), toc(t0));
end
end
