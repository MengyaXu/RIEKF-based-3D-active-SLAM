clc;
clear;
close all;

addpath("cmpt_units/");
addpath("env/");
addpath("planner/");
addpath("SLAM/");


featureCounts = 1:30:301;
benchmarkId = 3;

numExperiments = 10;
methodsToRun = {'RIEKF_trace', 'RIEKF_det', 'EKF_trace', 'EKF_det'};
useParallel = true;
parallelWorkers = [];
resultDir = fullfile(pwd, 'result_M', sprintf('bench_%03d', benchmarkId));
if exist(resultDir, 'dir') ~= 7
    mkdir(resultDir);
end
fprintf('Results -> %s  (benchmarkId=%d, %d experiments)\n', resultDir, benchmarkId, numExperiments);

opts = struct();
opts.numSteps = 4;          % must match func_feature_timing_core: init + 2 warm SLAM + 1 timed
opts.explore = 0;
opts.xyRange = [0, 50];
opts.zRange = [0, 4];
opts.initialPosition = [1; 1.5; 0.5];
opts.goal = [45; 45; 2];
opts.sigma_head = 0.01;
opts.sigma_odem = 0.01;
opts.sigma_r = 0.01;
opts.scoreMode = 'trace';
opts.getVPlanner = 'enum27';
opts.benchmarkId = benchmarkId;

featureCountsCol = featureCounts(:);
useParallel = prepareParallelPool(useParallel, parallelWorkers);

resultsByMethod = struct();
for m = 1:numel(methodsToRun)
    methodName = methodsToRun{m};
    resultFile = fullfile(resultDir, [methodName '.mat']);
    methodOpts = withMethodOptions(methodName, opts);
    resultsByMethod.(methodName) = loadOrInitMethodResult( ...
        resultFile, methodName, featureCountsCol, numExperiments, methodOpts);
end

pendingList = buildPendingExperimentList(resultsByMethod, methodsToRun, featureCountsCol, numExperiments);
nPending = size(pendingList, 1);
fprintf('\nPending (M, experiment) blocks: %d\n', nPending);

if nPending > 0
    if useParallel && nPending > 1
        blockResults = cell(nPending, 1);
        parfor k = 1:nPending
            blockResults{k} = runPairedExperimentBlock( ...
                pendingList(k, :), featureCountsCol, methodsToRun, opts);
        end
    else
        blockResults = cell(nPending, 1);
        for k = 1:nPending
            blockResults{k} = runPairedExperimentBlock( ...
                pendingList(k, :), featureCountsCol, methodsToRun, opts);
            if mod(k, 10) == 0 || k == nPending
                fprintf('Completed %d / %d experiment blocks\n', k, nPending);
            end
        end
    end
    resultsByMethod = mergeExperimentBlocks(resultsByMethod, methodsToRun, blockResults);
end

for m = 1:numel(methodsToRun)
    methodName = methodsToRun{m};
    methodResult = finalizeMethodResult(resultsByMethod.(methodName));
    resultsByMethod.(methodName) = methodResult;
    save(fullfile(resultDir, [methodName '.mat']), 'methodResult');
end

save(fullfile(resultDir, 'benchmark_settings.mat'), ...
    'benchmarkId', 'featureCounts', 'numExperiments', 'methodsToRun', 'opts');

% colors = lines(numel(methodsToRun));
c1 = [0.4660 0.6740 0.1880];
c2 = [0 0.4470 0.7410];
c3 = [0.8500 0.3250 0.0980];
c4 = [0.4940    0.1840    0.5560];
colors = [c3; c1; c2; c4;];
figure('Color', 'w');
xlim([1, featureCounts(end)-1]);
set(gca,'FontSize',20);
hold on;
for m = 1:numel(methodsToRun)
    methodName = methodsToRun{m};
    methodResult = resultsByMethod.(methodName);
    plot(featureCounts, methodResult.getV_mean_sec, 'Color', colors(m, :), 'LineWidth', 1.5, ...
        'DisplayName', methodName);
end
grid on;
xlabel('M');
ylabel('s');
legend('Location', 'northwest');
title('');

function seed = featureSeedForExperiment(experimentId, M, benchmarkId)
seed = 1000000 * benchmarkId + 100000 * experimentId + M;
end

function pendingList = buildPendingExperimentList(resultsByMethod, methodsToRun, featureCounts, numExperiments)
pendingList = zeros(0, 2);
for t = 1:numExperiments
    for i = 1:numel(featureCounts)
        needsRun = false;
        for m = 1:numel(methodsToRun)
            R = resultsByMethod.(methodsToRun{m});
            if isnan(R.getV_sec(i, t))
                needsRun = true;
                break;
            end
        end
        if needsRun
            pendingList(end + 1, :) = [i, t]; %#ok<AGROW>
        end
    end
end
end

function block = runPairedExperimentBlock(pair, featureCounts, methodsToRun, opts)
% One experiment: same feature map (seed) for every method at this M.
i = pair(1);
t = pair(2);
M = featureCounts(i);
seed = featureSeedForExperiment(t, M, opts.benchmarkId);

block = struct('rowIdx', i, 'experimentId', t, 'M', M, 'featureSeed', seed, 'methods', struct());
for m = 1:numel(methodsToRun)
    methodName = methodsToRun{m};
    methodOpts = withMethodOptions(methodName, opts);
    methodOpts.featureSeed = seed;
    S = runMethodTiming(methodName, M, methodOpts);
    block.methods.(matlab.lang.makeValidName(methodName)) = struct( ...
        'getV_sec', S.getV_mean_sec, ...
        'slam_sec', S.slam_mean_sec, ...
        'total_sec', S.total_step_mean_sec);
end
end

function resultsByMethod = mergeExperimentBlocks(resultsByMethod, methodsToRun, blockResults)
for k = 1:numel(blockResults)
    block = blockResults{k};
    i = block.rowIdx;
    t = block.experimentId;
    for m = 1:numel(methodsToRun)
        methodName = methodsToRun{m};
        fld = matlab.lang.makeValidName(methodName);
        R = block.methods.(fld);
        if isnan(resultsByMethod.(methodName).getV_sec(i, t))
            resultsByMethod.(methodName).getV_sec(i, t) = R.getV_sec;
            resultsByMethod.(methodName).slam_sec(i, t) = R.slam_sec;
            resultsByMethod.(methodName).total_sec(i, t) = R.total_sec;
        end
    end
end
end

function methodOpts = withMethodOptions(methodName, opts)
methodOpts = opts;
methodOpts.scoreMode = 'trace';
methodOpts.getVPlanner = 'enum27';
parts = split(string(methodName), "_");
if numel(parts) < 2
    error('active_M:unknownMethod', 'Method "%s" must be FILTER_trace or FILTER_det.', methodName);
end
tag = lower(char(parts(2)));
if strcmp(tag, 'enum27') || strcmp(tag, 'belief')
    methodOpts.getVPlanner = tag;
elseif strcmp(tag, 'trace') || strcmp(tag, 'det')
    methodOpts.getVPlanner = 'enum27';
    methodOpts.scoreMode = tag;
else
    error('active_M:unknownMethod', 'Unknown planner tag "%s" in "%s".', tag, methodName);
end
end

function useParallel = prepareParallelPool(useParallel, parallelWorkers)
if ~useParallel
    return;
end
try
    pool = gcp('nocreate');
    if isempty(pool)
        if isempty(parallelWorkers)
            parpool;
        else
            parpool(parallelWorkers);
        end
    end
catch ME
    warning('active_M:parallelUnavailable', ...
        'Parallel execution unavailable, falling back to serial mode: %s', ME.message);
    useParallel = false;
end
end

function methodResult = loadOrInitMethodResult(resultFile, methodName, featureCounts, numExperiments, opts)
if exist(resultFile, 'file') == 2
    S = load(resultFile, 'methodResult');
    if isfield(S, 'methodResult')
        methodResult = S.methodResult;
        if ~isCompatibleMethodResult(methodResult, methodName, featureCounts, numExperiments, opts)
            error('active_M:incompatibleResultFile', ...
                'Existing result file %s is incompatible with current benchmark settings.', resultFile);
        end
        methodResult.featureCounts = featureCounts;
        if ~isfield(methodResult, 'numExperiments') && isfield(methodResult, 'numTrials')
            methodResult.numExperiments = methodResult.numTrials;
        end
        methodResult.numExperiments = numExperiments;
        if isfield(methodResult, 'numTrials')
            methodResult = rmfield(methodResult, 'numTrials');
        end
        if ~isfield(methodResult, 'getV_std_sec')
            methodResult.getV_std_sec = nan(numel(featureCounts), 1);
        end
        methodResult.opts = opts;
        methodResult.benchmarkId = opts.benchmarkId;
        return;
    end
end
methodResult = initMethodResult(methodName, featureCounts, numExperiments, opts);
end

function ok = isCompatibleMethodResult(methodResult, methodName, featureCounts, numExperiments, opts)
nExp = numExperiments;
if isfield(methodResult, 'numExperiments')
    nExp = methodResult.numExperiments;
elseif isfield(methodResult, 'numTrials')
    nExp = methodResult.numTrials;
end
ok = isfield(methodResult, 'method') && strcmp(methodResult.method, methodName) && ...
    isfield(methodResult, 'featureCounts') && isequal(methodResult.featureCounts(:), featureCounts(:)) && ...
    nExp == numExperiments && ...
    isfield(methodResult, 'opts') && isequal(methodResult.opts, opts);
ok = ok && isfield(methodResult, 'benchmarkId') && isequal(methodResult.benchmarkId, opts.benchmarkId);
end

function methodResult = initMethodResult(methodName, featureCounts, numExperiments, opts)
methodResult = struct();
methodResult.method = methodName;
methodResult.benchmarkId = opts.benchmarkId;
methodResult.featureCounts = featureCounts(:);
methodResult.numExperiments = numExperiments;
methodResult.opts = opts;
methodResult.getV_sec = nan(numel(featureCounts), numExperiments);
methodResult.slam_sec = nan(numel(featureCounts), numExperiments);
methodResult.total_sec = nan(numel(featureCounts), numExperiments);
methodResult.getV_mean_sec = nan(numel(featureCounts), 1);
methodResult.getV_std_sec = nan(numel(featureCounts), 1);
methodResult.slam_mean_sec = nan(numel(featureCounts), 1);
methodResult.total_mean_sec = nan(numel(featureCounts), 1);
end

function methodResult = finalizeMethodResult(methodResult)
methodResult.getV_mean_sec = mean(methodResult.getV_sec, 2, 'omitnan');
methodResult.getV_std_sec = std(methodResult.getV_sec, 0, 2, 'omitnan');
methodResult.slam_mean_sec = mean(methodResult.slam_sec, 2, 'omitnan');
methodResult.total_mean_sec = mean(methodResult.total_sec, 2, 'omitnan');
end

function S = runMethodTiming(methodName, M, trialOpts)
parts = split(string(methodName), "_");
if numel(parts) < 2
    error('active_M:unknownMethod', 'Method "%s" must be FILTER_trace or FILTER_det.', methodName);
end
baseMethod = upper(char(parts(1)));

switch baseMethod
    case 'RIEKF'
        S = func_feature_timing_core('RIEKF', M, trialOpts);
    case 'EKF'
        S = func_feature_timing_core('EKF', M, trialOpts);
    otherwise
        error('active_M:unknownMethod', 'Unknown method "%s".', methodName);
end
end
