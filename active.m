clc;
clear;
close all;
addpath("cmpt_units/");
addpath("env/");
addpath("planner/");
addpath("SLAM/");
addpath("noise/");
op = 2;

idfList = [44 34 53];
methodsToRun = {'RIEKF_active', 'RIEKF_active_det', ...
    'RIEKF_util', 'EKF_util', 'EKF_active', 'RIEKF_circle'};
indexSigmaList = [2 4];

numMonteCarloRuns = 100;
monteCarloBaseMultiplier = 100;


noiseSourceMode = 'generate';
noiseSeedBase = 20261029;

% Skip case when output file already exists.
skipCompletedCases = true;
% skipCompletedCases = false;

useParallel = true;
parallelWorkers = []; % [] -> MATLAB default

saveRunInfo = true;
runTag = datestr(now, 'yyyymmdd_HHMMSS');
batchLogDir = fullfile(pwd, 'batch_logs');
if saveRunInfo && exist(batchLogDir, 'dir') ~= 7
    mkdir(batchLogDir);
end

noiseOptsTemplate = noiseOptsFromMode(noiseSourceMode);
noiseOptsTemplate.seedBase = noiseSeedBase;

monteCarloIndicesPerSigma = [];
indexListOverride = [];

fovDeg = [180 180];
mapFovDeg = [180 180];
resultTag = '';
actionMode = 'unicycle';
noiseOptsTemplate.actionMode = actionMode;
noiseOptsTemplate.fovDeg = fovDeg;
noiseOptsTemplate.mapFovDeg = mapFovDeg;
noiseOptsTemplate.resultTag = resultTag;
noiseOptsTemplate.blacklistReachedGoals = false;
for s = indexSigmaList
    d = sprintf('%dresult%s', s, resultTag);
    if exist(d, 'dir') ~= 7, mkdir(d); end
end

mcCfg = struct();
mcCfg.numRuns = numMonteCarloRuns;
mcCfg.baseMultiplier = monteCarloBaseMultiplier;
mcCfg.indicesPerSigma = monteCarloIndicesPerSigma;

% Ground-truth exploration references (cached in env/explRef<id>.mat) before the parfor.
buildExplorationReferences(idfList);

tasks = [];
for id_f = idfList
    tasks = [tasks, buildTaskList(indexSigmaList, indexListOverride, mcCfg, methodsToRun, id_f, op, noiseOptsTemplate)]; %#ok<AGROW>
end
fprintf('Total tasks: %d\n', numel(tasks));

taskResults = repmat(struct( ...
    'label', '', 'method', '', 'index_sigma', NaN, 'index', NaN, 'explore', NaN, ...
    'status', '', 'skipped', false, 'elapsed_sec', NaN, 'error_message', ''), numel(tasks), 1);

if useParallel
    p = gcp('nocreate');
    if isempty(p)
        if isempty(parallelWorkers)
            parpool;
        else
            parpool(parallelWorkers);
        end
    end

    parfor ti = 1:numel(tasks)
        taskResults(ti) = runOneTask(tasks(ti), skipCompletedCases);
    end
else
    for ti = 1:numel(tasks)
        taskResults(ti) = runOneTask(tasks(ti), skipCompletedCases);
    end
end

nOk = nnz(strcmp({taskResults.status}, 'ok'));
nSkip = nnz([taskResults.skipped]);
nFail = nnz(strcmp({taskResults.status}, 'failed'));
fprintf('\nBatch run finished. ok=%d, skipped=%d, failed=%d\n', nOk, nSkip, nFail);

if saveRunInfo
    runInfo = struct();
    runInfo.runTag = runTag;
    runInfo.timestamp = datestr(now, 31);
    runInfo.settings = struct( ...
        'idfList', idfList, 'op', op, ...
        'methodsToRun', {methodsToRun}, ...
        'indexSigmaList', indexSigmaList, ...
        'numMonteCarloRuns', numMonteCarloRuns, ...
        'monteCarloBaseMultiplier', monteCarloBaseMultiplier, ...
        'monteCarloIndicesPerSigma', {monteCarloIndicesPerSigma}, ...
        'indexListOverride', indexListOverride, ...
        'noiseSourceMode', noiseSourceMode, ...
        'noiseSeedBase', noiseSeedBase, ...
        'noiseOptsTemplate', noiseOptsTemplate, ...
        'skipCompletedCases', skipCompletedCases, ...
        'useParallel', useParallel, ...
        'parallelWorkers', parallelWorkers);
    runInfo.tasks = tasks;
    runInfo.results = taskResults;

    save(fullfile(batchLogDir, ['batch_run_' runTag '.mat']), 'runInfo');
end

function tasks = buildTaskList(indexSigmaList, indexListOverride, mcCfg, methodsToRun, id_f, op, noiseOptsTemplate)
tasks = struct('method', {}, 'index_sigma', {}, 'index', {}, 'explore', {}, 'id_f', {}, ...
    'op', {}, 'label', {}, 'result_file', {}, 'noiseOpts', {});
sigmas = indexSigmaList(:).';

if ~isempty(mcCfg.indicesPerSigma)
    if ~iscell(mcCfg.indicesPerSigma) || numel(mcCfg.indicesPerSigma) ~= numel(sigmas)
        error('active:mcIdx', 'monteCarloIndicesPerSigma must be a cell array with numel = numel(indexSigmaList).');
    end
end

for sigmaIdx = 1:numel(sigmas)
    index_sigma = sigmas(sigmaIdx);

    if ~isempty(indexListOverride)
        idxList = indexListOverride(:).';
    elseif ~isempty(mcCfg.indicesPerSigma)
        idxList = mcCfg.indicesPerSigma{sigmaIdx}(:).';
    else
        idxList = index_sigma * mcCfg.baseMultiplier + (1:mcCfg.numRuns);
    end

    for index = idxList
        if any(strcmp(methodsToRun, 'RIEKF_active'))
            tasks(end + 1) = makeTask('RIEKF_active', index_sigma, index, 0, id_f, op, noiseOptsTemplate); %#ok<AGROW>
            tasks(end + 1) = makeTask('RIEKF_active', index_sigma, index, 1, id_f, op, noiseOptsTemplate); %#ok<AGROW>
        end
        if any(strcmp(methodsToRun, 'RIEKF_active_det'))
            tasks(end + 1) = makeTask('RIEKF_active_det', index_sigma, index, 0, id_f, op, noiseOptsTemplate); %#ok<AGROW>
        end
        if any(strcmp(methodsToRun, 'EKF_active'))
            tasks(end + 1) = makeTask('EKF_active', index_sigma, index, 0, id_f, op, noiseOptsTemplate); %#ok<AGROW>
            tasks(end + 1) = makeTask('EKF_active', index_sigma, index, 1, id_f, op, noiseOptsTemplate); %#ok<AGROW>
        end
        if any(strcmp(methodsToRun, 'EKF_active_det'))
            tasks(end + 1) = makeTask('EKF_active_det', index_sigma, index, 0, id_f, op, noiseOptsTemplate); %#ok<AGROW>
        end
        if any(strcmp(methodsToRun, 'RIEKF_dopt'))
            tasks(end + 1) = makeTask('RIEKF_dopt', index_sigma, index, 1, id_f, op, noiseOptsTemplate); %#ok<AGROW>
        end
        if any(strcmp(methodsToRun, 'RIEKF_util'))
            tasks(end + 1) = makeTask('RIEKF_util', index_sigma, index, 1, id_f, op, noiseOptsTemplate); %#ok<AGROW>
        end
        if any(strcmp(methodsToRun, 'EKF_util'))
            tasks(end + 1) = makeTask('EKF_util', index_sigma, index, 1, id_f, op, noiseOptsTemplate); %#ok<AGROW>
        end
        if any(strcmp(methodsToRun, 'RIEKF_utiltr'))
            tasks(end + 1) = makeTask('RIEKF_utiltr', index_sigma, index, 1, id_f, op, noiseOptsTemplate); %#ok<AGROW>
        end
        if any(strcmp(methodsToRun, 'EKF_utiltr'))
            tasks(end + 1) = makeTask('EKF_utiltr', index_sigma, index, 1, id_f, op, noiseOptsTemplate); %#ok<AGROW>
        end
        if any(strcmp(methodsToRun, 'EKF_dopt'))
            tasks(end + 1) = makeTask('EKF_dopt', index_sigma, index, 1, id_f, op, noiseOptsTemplate); %#ok<AGROW>
        end
        if any(strcmp(methodsToRun, 'RIEKF_dopt_tr'))
            tasks(end + 1) = makeTask('RIEKF_dopt_tr', index_sigma, index, 0, id_f, op, noiseOptsTemplate); %#ok<AGROW>
        end
        if any(strcmp(methodsToRun, 'RIEKF_circle'))
            tasks(end + 1) = makeTask('RIEKF_circle', index_sigma, index, 1, id_f, op, noiseOptsTemplate); %#ok<AGROW>
        end
    end
end
end

function d = experimentResultDir(noiseOpts, index_sigma)
[~, d] = experimentCfg(noiseOpts, index_sigma);
end

function t = makeTask(method, index_sigma, index, explore, id_f, op, noiseOpts)
resultStem = methodToResultStem(method);
fileName = sprintf('%d%s%d%d%d.mat', index, resultStem, op, explore, id_f);
t = struct( ...
    'method', method, 'index_sigma', index_sigma, 'index', index, 'explore', explore, ...
    'id_f', id_f, 'op', op, ...
    'label', sprintf('%s env=%d sigma=%d idx=%d exp=%d', method, id_f, index_sigma, index, explore), ...
    'result_file', fullfile(experimentResultDir(noiseOpts, index_sigma), fileName), ...
    'noiseOpts', noiseOpts);
end

function stem = methodToResultStem(method)
switch method
    case 'RIEKF_active'
        stem = 'RIEKF_active';
    case 'RIEKF_active_det'
        stem = 'RIEKF_active_det';
    case 'EKF_active'
        stem = 'EKF_active';
    case 'EKF_active_det'
        stem = 'EKF_active_det';
    case 'RIEKF_circle'
        stem = 'RIEKFc';
    case {'RIEKF_dopt', 'RIEKF_dopt_tr'}
        stem = 'RIEKF_dopt';
    case {'RIEKF_util', 'EKF_util', 'EKF_dopt', 'RIEKF_utiltr', 'EKF_utiltr'}
        stem = method;
    otherwise
        stem = method;
end
end

function result = runOneTask(task, skipCompletedCases)
result = struct( ...
    'label', task.label, 'method', task.method, ...
    'index_sigma', task.index_sigma, 'index', task.index, 'explore', task.explore, ...
    'status', 'pending', 'skipped', false, 'elapsed_sec', NaN, 'error_message', '');

if skipCompletedCases && exist(task.result_file, 'file') == 2
    result.status = 'skipped';
    result.skipped = true;
    fprintf('[SKIP] %s\n', task.label);
    return;
end

noiseOpts = [];
if isfield(task, 'noiseOpts') && ~isempty(task.noiseOpts)
    noiseOpts = task.noiseOpts;
end

t0 = tic;
try
    fprintf('[RUN ] %s\n', task.label);
    switch task.method
        case 'RIEKF_active'
            func_RIEKF_active(task.index, task.index_sigma, task.explore, task.id_f, task.op, noiseOpts, 'trace');
        case 'RIEKF_active_det'
            func_RIEKF_active(task.index, task.index_sigma, task.explore, task.id_f, task.op, noiseOpts, 'det');
        case 'EKF_active'
            func_EKF_active(task.index, task.index_sigma, task.explore, task.id_f, task.op, noiseOpts, 'trace');
        case 'EKF_active_det'
            func_EKF_active(task.index, task.index_sigma, task.explore, task.id_f, task.op, noiseOpts, 'det');
        case 'RIEKF_dopt'
            func_RIEKF_active(task.index, task.index_sigma, 1, task.id_f, task.op, noiseOpts, 'trace', 'dopt');
        case 'RIEKF_util'
            func_RIEKF_active(task.index, task.index_sigma, 1, task.id_f, task.op, noiseOpts, 'trace', 'util');
        case 'EKF_util'
            func_EKF_active(task.index, task.index_sigma, 1, task.id_f, task.op, noiseOpts, 'trace', 'util');
        case 'RIEKF_utiltr'
            func_RIEKF_active(task.index, task.index_sigma, 1, task.id_f, task.op, noiseOpts, 'trace', 'util_tr');
        case 'EKF_utiltr'
            func_EKF_active(task.index, task.index_sigma, 1, task.id_f, task.op, noiseOpts, 'trace', 'util_tr');
        case 'EKF_dopt'
            func_EKF_active(task.index, task.index_sigma, 1, task.id_f, task.op, noiseOpts, 'trace', 'dopt');
        case 'RIEKF_dopt_tr'
            func_RIEKF_active(task.index, task.index_sigma, 0, task.id_f, task.op, noiseOpts, 'trace', 'dopt');
        case 'RIEKF_circle'
            func_RIEKF_circle(task.index, task.index_sigma, task.id_f, task.op, noiseOpts);
        otherwise
            error('Unknown method: %s', task.method);
    end
    result.status = 'ok';
catch ME
    result.status = 'failed';
    result.error_message = getReport(ME, 'basic', 'hyperlinks', 'off');
    fprintf(2, '[FAIL] %s\n%s\n', task.label, ME.message);
end
result.elapsed_sec = toc(t0);
end

function o = noiseOptsFromMode(mode)
switch lower(strtrim(mode))
    case 'generate'
        o = struct('preferGeneratedGaussian', true, 'persistNoiseLibrary', false, ...
            'saveIfMissing', false, 'forceRegenerate', false);
    case 'legacy'
        o = struct('preferGeneratedGaussian', false, 'persistNoiseLibrary', false, ...
            'saveIfMissing', false, 'forceRegenerate', false);
    case 'library'
        o = struct('preferGeneratedGaussian', true, 'persistNoiseLibrary', true, ...
            'saveIfMissing', true, 'forceRegenerate', false);
    otherwise
        error('active:noiseMode', ...
            'Unknown noiseSourceMode ''%s''. Use generate, legacy, or library.', mode);
end
end
