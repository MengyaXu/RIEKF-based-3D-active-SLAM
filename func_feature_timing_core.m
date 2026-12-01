function stats = func_feature_timing_core(methodName, M, opts)
%FUNC_FEATURE_TIMING_CORE Lightweight planning+SLAM timing benchmark.
%   stats = func_feature_timing_core(methodName, M, opts)
%   methodName: 'RIEKF' or 'EKF'
%
%   After landmark init: two fixed-u SLAM steps (not timed), then one
%   getV + SLAM step (timed). Warmup control u_fixed is hardcoded below.
%
%   This benchmark removes voxel env loading, collision checks, frontier
%   planning, and file saving. All landmarks are initialized at step 1 and
%   treated as visible at every later step.

if nargin < 1 || isempty(methodName), methodName = 'RIEKF'; end
if nargin < 2 || isempty(M), M = 60; end
if nargin < 3 || isempty(opts), opts = struct(); end

ensureFeatureTimingPaths();
opts = fillDefaultOpts(opts);

methodName = upper(char(methodName));
feature = getFeature0(M, opts.featureSeed, opts.xyRange, opts.zRange);
Pose = zeros(3, 4, opts.numSteps);
Pose(:, :, 1) = [eye(3), opts.initialPosition(:)];
goal = opts.goal(:);
vis_feat = (1:M).';

sigma_head = opts.sigma_head;
sigma_odem = opts.sigma_odem;
sigma_r = opts.sigma_r;
sigma_feat2 = repmat(sigma_r^2, 3, 1);

noise_odem = zeros(6, opts.numSteps);
noise_feat = repmat({zeros(3, 1)}, M, opts.numSteps);

state = Pose(:, :, 1);
for j = 1:M
    zj = Pose(1:3, 1:3, 1)' * (feature(:, j) - Pose(:, 4, 1)) + noise_feat{j, 1};
    state = [state, state(:, 4) + zj]; %#ok<AGROW>
end

P = spalloc(6 + 3 * M, 6 + 3 * M, max(6, 3 * M));
if M > 0
    P(7:end, 7:end) = spdiags(repmat(sigma_feat2, M, 1), 0, 3 * M, 3 * M);
end

nWarmupSlam = 2;
nTimed = 1;
timedIdx = 0;
% Fixed control for warmup SLAM (same for RIEKF/EKF and all score modes).
u_fixed = [0; 0; pi/12; 0.2; 0; 0];

stats = struct();
stats.method = char(methodName);
stats.getVPlanner = char(plannerLabel(opts));
stats.scoreMode = char(opts.scoreMode);
stats.M = M;
stats.numSteps = opts.numSteps;
stats.nWarmupSlamSteps = nWarmupSlam;
stats.nTimedPlanSteps = nTimed;
stats.goal = goal;
stats.feature = feature;
stats.getV_time_sec = nan(nTimed, 1);
stats.slam_time_sec = nan(nTimed, 1);
stats.total_step_time_sec = nan(nTimed, 1);
stats.debugInfo = cell(nTimed, 1);

for i = 2:opts.numSteps
    Q = blkdiag(sigma_head^2 * speye(3), sigma_odem^2 * speye(3), sparse(3 * M, 3 * M));

    if i <= 1 + nWarmupSlam
        u = u_fixed;
    else
        tGetV = tic;
        planner = 'enum27';
        if isfield(opts, 'getVPlanner') && ~isempty(opts.getVPlanner)
            planner = lower(char(opts.getVPlanner));
        end
        switch methodName
            case 'RIEKF'
                switch planner
                    case 'belief'
                        [u, debugInfo] = getV_RIEKF_belief_allvisible(state, P, Q, goal, opts.explore, sigma_r, vis_feat, M);
                    otherwise
                        [u, debugInfo] = getV_RIEKF_allvisible(state, P, Q, goal, opts.explore, sigma_r, vis_feat, M, opts.scoreMode);
                end
            case 'EKF'
                switch planner
                    case 'belief'
                        [u, debugInfo] = getV_EKF_belief_allvisible(state, P, Q, goal, opts.explore, sigma_r, vis_feat, M);
                    otherwise
                        [u, debugInfo] = getV_EKF_allvisible(state, P, Q, goal, opts.explore, sigma_r, vis_feat, M, opts.scoreMode);
                end
            otherwise
                error('func_feature_timing_core:method', 'Unknown method "%s".', methodName);
        end
        timedIdx = timedIdx + 1;
        stats.getV_time_sec(timedIdx) = toc(tGetV);
        stats.debugInfo{timedIdx} = debugInfo;
    end

    tSlam = tic;
    switch methodName
        case 'RIEKF'
            [state, P, Pose(:, :, i)] = stepRIEKF(state, P, Pose(:, :, i - 1), u, Q, feature, noise_odem(:, i), noise_feat(:, i), vis_feat, sigma_feat2);
        case 'EKF'
            [state, P, Pose(:, :, i)] = stepEKF(state, P, Pose(:, :, i - 1), u, Q, feature, noise_odem(:, i), noise_feat(:, i), vis_feat, sigma_feat2);
    end
    slamSec = toc(tSlam);
    if i > 1 + nWarmupSlam
        stats.slam_time_sec(timedIdx) = slamSec;
        stats.total_step_time_sec(timedIdx) = stats.getV_time_sec(timedIdx) + slamSec;
    end
end

stats.getV_mean_sec = mean(stats.getV_time_sec, 'omitnan');
stats.slam_mean_sec = mean(stats.slam_time_sec, 'omitnan');
stats.total_step_mean_sec = mean(stats.total_step_time_sec, 'omitnan');
end

function [state, P, poseNext] = stepRIEKF(state, P, posePrev, u, Q, feature, noiseOdem, noiseFeatStep, vis_feat, sigma_feat2)
M = size(feature, 2);
[~, poseNext] = RIEKF_predict(1, u, Q, P, posePrev, noiseOdem);
[P_pre, x_pre] = RIEKF_predict(2, u, Q, P, state, noiseOdem);

z = measurementVector(poseNext, feature, noiseFeatStep);
if M > 0
    [H, z_est] = buildRIEKFAllVisibleLinearization(x_pre);
    N_ = spdiags(repmat(sigma_feat2, M, 1), 0, 3 * M, 3 * M);
    K = P_pre * H' / (H * P_pre * H' + N_);
    [state, P] = RIEKF_update(x_pre, K, z, H, P_pre, z_est, [], sigma_feat2);
else
    state = x_pre;
    P = P_pre;
end
end

function [state, P, poseNext] = stepEKF(state, P, posePrev, u, Q, feature, noiseOdem, noiseFeatStep, vis_feat, sigma_feat2)
M = size(feature, 2);
[~, poseNext] = predict(1, u, Q, P, posePrev, noiseOdem);
[P_pre, x_pre] = predict(2, u, Q, P, state, noiseOdem);

z = measurementVector(poseNext, feature, noiseFeatStep);
if M > 0
    [H, z_est] = buildEKFAllVisibleLinearization(x_pre);
    N_ = spdiags(repmat(sigma_feat2, M, 1), 0, 3 * M, 3 * M);
    K = P_pre * H' / (H * P_pre * H' + N_);
    [state, P] = KF_update(x_pre, K, z, H, P_pre, z_est, [], sigma_feat2);
else
    state = x_pre;
    P = P_pre;
end
end

function z = measurementVector(pose, feature, noiseFeatStep)
M = size(feature, 2);
if M == 0
    z = zeros(0, 1);
    return;
end

rot = pose(1:3, 1:3);
pos = pose(:, 4);
zMat = rot' * (feature - repmat(pos, 1, M));
for j = 1:M
    zMat(:, j) = zMat(:, j) + noiseFeatStep{j};
end
z = reshape(zMat, [], 1);
end

function opts = fillDefaultOpts(opts)
% Total pose frames: 1 init + 2 fixed-u SLAM + 1 timed planning+SLAM (fixed in core).
opts.numSteps = 4;
if ~isfield(opts, 'featureSeed') || isempty(opts.featureSeed), opts.featureSeed = 1; end
if ~isfield(opts, 'xyRange') || isempty(opts.xyRange), opts.xyRange = [0, 50]; end
if ~isfield(opts, 'zRange') || isempty(opts.zRange), opts.zRange = [0, 4]; end
if ~isfield(opts, 'initialPosition') || isempty(opts.initialPosition), opts.initialPosition = [1; 1.5; 0.5]; end
if ~isfield(opts, 'goal') || isempty(opts.goal), opts.goal = [45; 45; 2]; end
if ~isfield(opts, 'explore') || isempty(opts.explore), opts.explore = 0; end
if ~isfield(opts, 'sigma_head') || isempty(opts.sigma_head), opts.sigma_head = 0.01; end
if ~isfield(opts, 'sigma_odem') || isempty(opts.sigma_odem), opts.sigma_odem = 0.01; end
if ~isfield(opts, 'sigma_r') || isempty(opts.sigma_r), opts.sigma_r = 0.01; end
if ~isfield(opts, 'scoreMode') || isempty(opts.scoreMode), opts.scoreMode = 'trace'; end
if ~isfield(opts, 'getVPlanner') || isempty(opts.getVPlanner), opts.getVPlanner = 'enum27'; end
end

function label = plannerLabel(opts)
if isfield(opts, 'getVPlanner') && ~isempty(opts.getVPlanner)
    label = lower(char(opts.getVPlanner));
else
    label = 'enum27';
end
end

function ensureFeatureTimingPaths()
rootDir = fileparts(mfilename('fullpath'));
addpath(fullfile(rootDir, 'cmpt_units'));
addpath(fullfile(rootDir, 'env'));
addpath(fullfile(rootDir, 'planner'));
addpath(fullfile(rootDir, 'SLAM'));
end
