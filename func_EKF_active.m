function func_EKF_active(index, index_sigma, explore, id_f, op, noiseOptsOverride, scoreMode, goalMode)
% goalMode: 'frontier' (default), 'util' (selectFrontierGoal_util) or 'dopt'
%           (selectFrontierGoal_dopt), all with the EKF covariance; use explore=1 for util/dopt.
if nargin < 1 || isempty(index), index = 201; end
if nargin < 2 || isempty(index_sigma), index_sigma = 2; end
if nargin < 3 || isempty(explore), explore = 1; end
if nargin < 4 || isempty(id_f), id_f = 44; end
if nargin < 5 || isempty(op), op = 2; end
if nargin < 6, noiseOptsOverride = []; end
if nargin < 7 || isempty(scoreMode), scoreMode = 'trace'; end
% Reset persistent stall counters so runs on the same parfor worker are independent.
clear getV_RIEKF_v2 getV_RIEKF_v2_det getV_EKF_v2 getV_EKF_v2_det
if strcmpi(scoreMode, 'det') && explore ~= 0
    error('func_EKF_active:detExplore', 'det mode only supports explore=0.');
end
batchMode = true;
resultStem = 'EKF_active';
if strcmpi(scoreMode, 'det')
    resultStem = 'EKF_active_det';
end
if nargin < 8 || isempty(goalMode), goalMode = 'frontier'; end
if strcmpi(goalMode, 'dopt')
    resultStem = 'EKF_dopt';
elseif strcmpi(goalMode, 'util')
    resultStem = 'EKF_util';
elseif strcmpi(goalMode, 'util_tr')
    resultStem = 'EKF_utiltr';    % trace instead of log det in the localizability term
end

%% Initialization

if op == 1
    % u = readmatrix('v.txt');
    % u = u';
    load(['result200\205' resultStem '213.mat'], 'u')
end

record = 0;
if record == 1
    video = VideoWriter(['video/EKF' num2str(index) num2str(op) num2str(explore) num2str(id_f) '.avi']);
    video.FrameRate = 5;
    video.Quality = 100;
    open(video);

    video2 = VideoWriter(['video/EKFenv' num2str(index) num2str(op) num2str(explore) num2str(id_f) '.avi']);
    video2.FrameRate = 5;
    video2.Quality = 100;
    open(video2);
end

load(['env/envVoxel' num2str(id_f) '.mat'], 'env', 'M', 'feature', 'planningState');
% N = 221;
N = 1000;
N_elipse = 201;

% Pose = [0; 0; 0; 7; 40; 4];
Pose = [eye(3), [1; 1.5; 0.5]];
% Pose = [0; 0; 0; 1; 1.5; 0.5];
% Pose = [0; 0; 0; -0.5; 0; 0];
range = [0.1;5];

% goalflag = zeros(length(goalx), length(goaly), length(goalz));

noiseCfg = buildNoiseCfg(noiseOptsOverride);
[sigma_head, sigma_odem, sigma_r, noise_odem, noise_feat, ~] = ...
    loadNoiseCase(index, index_sigma, N, M, noiseCfg);
sigma_feat2 = [sigma_r^2; sigma_r^2; sigma_r^2];

envPlan = env;
planningCfg = struct();
planningCfg.mode = '3d';
planningCfg.zLayer = 2;
planningCfg.infoRadius = 2;
planningCfg.wInfo = 1.0;
planningCfg.wDist = 1.0;      % frontier distance weight (normalized terms, unit weights as in Makarenko et al. 2002)
planningCfg.robotRadius = 0.2;
[sensorCfg, resultDir, blacklistReached, mapCfg, actionMode] = experimentCfg(noiseOptsOverride, index_sigma);   % landmark / mapping FOV (deg), default 180x180
[replayU, replayEnd] = replayCfg(noiseOptsOverride);   % replay mode: recorded controls, no planning
env.sensorFov = sensorCfg;
envPlan.sensorFov = sensorCfg;
envPlan.actionMode = actionMode;   % candidate action set used by the local planner
planningCfg.fovCfg = mapCfg;     % mapping sensor: voxel map update and frontiers

inflateVox = ceil(planningCfg.robotRadius / env.res);
if inflateVox > 0
    kernel = true(2 * inflateVox + 1, 2 * inflateVox + 1, 2 * inflateVox + 1);
    envPlan.occInflated = convn(double(env.occ), double(kernel), 'same') > 0;
    envPlan.inflateVox = inflateVox;
end

% Ground-truth exploration reference (reachable free space, observable features) and an
% evaluation-only record of voxels seen from the TRUE poses; neither is used for planning.
explRef = explorationReference(id_f, envPlan, planningState, feature, Pose(1:3, 4), range, planningCfg.robotRadius);
sensedMask = false(size(planningState.mapState));
endReason = 'maxSteps';

navCfg = struct();
navCfg.reachXY = 0.50;
navCfg.reachZ = 0.20;
navCfg.require3D = false;
stallCfg = navigationStallConfig(noiseOptsOverride); % shared recovery settings

vizCfg = struct();
vizCfg.enableFigure1 = true;
vizCfg.showEnv = true;
vizCfg.envAlpha = 0.08;
vizCfg.showVisibilityLines = true;
vizCfg.showBodyAxes = true;
vizCfg.axisLength = 0.8;
vizCfg.showFovCone = false;
vizCfg.fovRange = range(2);
vizCfg.fovAlpha = 0.10;
vizCfg.fovWireframeOnly = true;
vizCfg.showCovariance = true;
vizCfg.showFeatureCovariance = true;
vizCfg.enableFigure2 = true;
vizCfg.drawOnlyFinal = false;     % true: only render final figure 1/2
vizCfg.realtime = false;
vizCfg.pauseSec = 0.5;
vizCfg.updateEveryK = 1;
if batchMode
    vizCfg.enableFigure1 = false;
    vizCfg.enableFigure2 = false;
    vizCfg.realtime = false;
end

num_unseen = 0;
num_vis = 0;
subgoal = [];
vis_feat = [];
unknown = [];
occ = [];
free = [];
%%
er2_o = [];
er2_p = [];
er2 = [];
ef2 = [];
NEES_orientation = [];
NEES_position = [];
NEES_pose = [];
NEES_f = [];

t = [];
    step_vis = 0;
hVis = struct();
hMap2 = struct();
goals = [];
goal = [];
goalID = [];
% 360-deg sensor sweep at each destination: part of the integrated-exploration
% baseline sequence (Makarenko et al. 2002, step 6); only enabled for goalMode='util'.
enableGoalSpin = any(strcmpi(goalMode, {'util', 'util_tr'}));
spinStepsRemaining = 0;
spinYawStep = pi / 3;
hasSpunAtCurrentGoal = false;
stallState = [];
didSpinControl = false; % whether the previous executed action was a prescribed sweep
stallReplanLog = struct('step', {}, 'goalID', {}, 'subgoal', {}, ...
    'referenceDistance', {}, 'bestDistance', {}, 'noProgressSteps', {});
tTotalStart = tic;
for i = 1:N
    % i % suppress per-step console echo (batch)
    if vizCfg.enableFigure2 && ~vizCfg.drawOnlyFinal
        fig2 = figure(2);
    end
    if vizCfg.enableFigure1 && ~vizCfg.drawOnlyFinal
        f = figure(1);
    end
%     sigma_Feat{i} = [];
    vis_line = [];
    unvis_line = [];
    z = [];
    z_est = [];
    z_delta = [];
    z_new = [];
    z_new_est = [];
    if i == 1
        x = Pose;
        for j = 1:M
            y = Pose(1:3, 1:3, i)' * (feature(:, j) - Pose(1:3, 4, i));
            zj = y;
            zj = zj + noise_feat{j, i};
            z = [z; zj];

            vis = canObserveFeature(Pose(:, :, i), feature(1:3, j), env, range);
            if vis == 1
                xfj = x(:, 4) + zj;
                x = [x, xfj];
                visble(j, i) = 1;
                vis_line = [vis_line, Pose(:, 4, i), feature(:, j)];
%                 sigma_Feat{i} = [sigma_Feat{i}; sigma_feat2];
                vis_feat = [vis_feat; j];
                num_vis = num_vis + 1;
            else
                visble(j, i) = 0;
            end
        end
%         mi = M;
        mi = length(vis_feat);
        if step_vis == 0 && mi == M
            step_vis = 1;
        end
        P = zeros(6 + 3*mi, 6 + 3*mi);
        P(7:end,7:end) = diag(repmat(sigma_feat2, mi, 1));
        P = sparse(P);
        X_all{1} = x;
        x_pre = x;
        xr = x(:, 4);
        traceP_all = trace(P);
        Z{i} = z;
        
        if vizCfg.enableFigure1 && ~vizCfg.drawOnlyFinal
            [hVis] = initFigure1Handles(feature, Pose, vis_line, unvis_line, xr, x, P, vis_feat, M, N_elipse, env, vizCfg);
        end
    else
%         Q = sparse(blkdiag(sigma_head^2 * eye(3), sigma_odem^2 * eye(3)));
        Q = sparse(blkdiag(sigma_head^2 * eye(3), sigma_odem^2 * eye(3), zeros(3*m)));
        
        % prediction

        tStartPlan = tic;
        % Voxel map: sensed from the true pose, registered with the estimated pose.
        planningState = updatePlanningState(planningState, x(:, 1:4), range, envPlan, planningCfg, Pose(:, :, i-1));
        sensedMask = updateSensedMask(sensedMask, Pose(:, :, i-1), range, env, planningState, mapCfg);   % evaluation only
        if vizCfg.enableFigure2 && ~vizCfg.drawOnlyFinal
            if ~isfield(hMap2, 'h_unknown')
                hMap2 = initFigure2Handles(planningState);
            end
        end

        if ~isempty(replayU)
            % Replay mode: execute the recorded controls of a source run with the same
            % noise realization (same true trajectory and measurements); no planning.
            if i - 1 > size(replayU, 2)
                endReason = replayEnd;
                break;
            end
            u(:, i - 1) = replayU(:, i - 1);
        else
            % Discard an occupied destination before action/spin selection.
            % Clear its ID so it is not counted as a successfully reached goal.
            if isFrontierGoalOccupied(planningState, goalID)
                goal = [];
                goalID = [];
                goals = [];
                subgoal = [];
                n = 1;
                spinStepsRemaining = 0;
                hasSpunAtCurrentGoal = false;
                stallState = [];
            end

            % Observe progress achieved after the previous navigation action.
            planningState.navigationStep = i;
            pauseStall = didSpinControl || (enableGoalSpin && ...
                (spinStepsRemaining > 0 || (~isempty(goal) && isWaypointReached(x(:, 4), goal, navCfg))));
            if stallCfg.stallEnabled && op ~= 1 && ~pauseStall
                [stallState, stalled] = updateNavigationProgress(stallState, x(:, 4), ...
                    subgoal, goalID, navCfg, stallCfg, true);
                if stalled
                    stallReplanLog(end + 1) = struct('step', i, 'goalID', goalID, ...
                        'subgoal', subgoal, 'referenceDistance', stallState.referenceDistance, ...
                        'bestDistance', stallState.bestDistance, 'noProgressSteps', stallState.noProgressSteps);
                    if stallCfg.stallVerbose
                        fprintf('Stall replan at step %d: goal [%d %d %d], no progress for %d navigation steps.\n', ...
                            i, goalID(1), goalID(2), goalID(3), stallState.noProgressSteps);
                    end
                    planningState = deferFrontierGoal(planningState, goalID, i, stallCfg.stallCooldownSteps);
                    goal = []; goalID = []; goals = []; subgoal = [];
                    n = 1; spinStepsRemaining = 0; hasSpunAtCurrentGoal = false;
                    stallState = [];
                end
            end

            didSpinControl = false;
            if enableGoalSpin
                if ~isempty(goal) && isWaypointReached(x(:, 4), goal, navCfg) && spinStepsRemaining == 0 && ~hasSpunAtCurrentGoal
                    spinStepsRemaining = round(2 * pi / spinYawStep);
                    hasSpunAtCurrentGoal = true;
                end
                if spinStepsRemaining > 0
                    didSpinControl = true;
                    spinStepsRemaining = spinStepsRemaining - 1;
                end
            end

            needReplan = ~didSpinControl && ((i == 2) || isWaypointReached(x(:, 4), goal, navCfg));
            if needReplan
                if blacklistReached && i > 2 && ~isempty(goalID)
                    % Goal reached: count it; selectFrontierGoal blacklists a voxel reached K times.
                    if ~isfield(planningState, 'frontierReached'), planningState.frontierReached = []; end
                    planningState.frontierReached(end + 1) = sub2ind(size(planningState.mapState), goalID(1), goalID(2), goalID(3));
                end
                n = 1;
                hasSpunAtCurrentGoal = false;
                if any(strcmpi(goalMode, {'util', 'util_tr', 'dopt'}))
                    if any(strcmpi(goalMode, {'util', 'util_tr'}))
                        utilCfg = struct('metric', 'logdet');
                        if strcmpi(goalMode, 'util_tr'), utilCfg.metric = 'trace'; end
                        [goal, goalID, goals, gInfo] = selectFrontierGoal_util(planningState, x, P, ...
                            planningCfg, sigma_r, vis_feat, range, 'ekf', utilCfg);
                    else
                        [goal, goalID, goals, gInfo] = selectFrontierGoal_dopt(planningState, x, P, Q, ...
                            planningCfg, sigma_r, vis_feat, range, struct(), 'ekf');
                    end
                    if isempty(goal)
                        endReason = frontierTerminationReason(gInfo);
                        break;
                    end
                else
                [goal, goalID, ~, frontierInfo] = selectFrontierGoal(planningState, x(:, 4), planningCfg);
                if isempty(goal)
                    endReason = frontierTerminationReason(frontierInfo);
                    break;
                end
                goals = planPathGrid(planningState, x(:, 4), goalID, planningCfg, explore);
                end
                if isempty(goals)
                    endReason = 'noPath';
                    break;
                end
                if vizCfg.enableFigure2 && ~vizCfg.drawOnlyFinal
                    if ~isfield(hMap2, 'h_unknown')
                        hMap2 = initFigure2Handles(planningState);
                    end
                    updateFigure2Handles(hMap2, planningState, planningCfg, goals, goal, x(:, 4));
                end
            end

            % Waypoint skipping: if robot has already passed later waypoints,
            % jump directly to the next one after the furthest reached point.
            if ~isempty(goals) && ~isempty(subgoal)
                idxReached = findFurthestReachedWaypoint(x(:, 4), goals, n, navCfg);
                if idxReached >= n
                    n = min(idxReached + 1, size(goals, 2) + 1);
                    subgoal = goals(:, min(n, size(goals, 2)));
                end
            end

            needNextSubgoal = (i == 2) || isWaypointReached(x(:, 4), subgoal, navCfg);
            if needNextSubgoal
                if n > size(goals, 2)
                    subgoal = goals(:, end);
                else
                    subgoal = goals(:, n);
                end
                n = min(n + 1, size(goals, 2) + 1);
            end

            if stallCfg.stallEnabled
                [stallState, ~] = updateNavigationProgress(stallState, x(:, 4), ...
                    subgoal, goalID, navCfg, stallCfg, false);
            end
            if op ~= 1
                %[u(:, i - 1), ~] = getV_EKF(x, P, Q, subgoal, explore, range, envPlan, sigma_r, vis_feat, M, planningState, planningCfg.robotRadius);
                if strcmpi(scoreMode, 'det')
                    [u(:, i - 1), ~] = getV_EKF_v2_det(x, P, Q, subgoal, explore, range, envPlan, sigma_r, vis_feat, M, planningState, planningCfg.robotRadius, Pose(:, :, i-1));
                else
                    [u(:, i - 1), ~] = getV_EKF_v2(x, P, Q, subgoal, explore, range, envPlan, sigma_r, vis_feat, M, planningState, planningCfg.robotRadius, Pose(:, :, i-1));
                end
            end
            if didSpinControl
                u(:, i - 1) = [0; 0; spinYawStep; 0; 0; 0];   % 360-deg sweep at the destination
            end
        end
        tc = toc(tStartPlan);
        t = [t; tc];
        [~, Pose(:, :, i)] = predict(1, u(:,i-1), Q, P, Pose(:, :, i-1), noise_odem(:, i));
        vis = isSegmentFree(Pose(:, 4,i-1), Pose(:, 4, i), envPlan, planningCfg.robotRadius);
        if vis == 0
            u(4:6, i-1) = [0;0;0];
            if sum(u(:, i-1)) == 0
                u(:, i-1) = [0; 0; pi/3; 0; 0; 0];
            end
            [~, Pose(:, :, i)] = predict(1, u(:,i-1), Q, P, Pose(:, :, i-1), noise_odem(:, i));
        end

        [P_pre, x_pre] = predict(2, u(:,i-1), Q, P, x, noise_odem(:, i));
        %feature measurement
        k = 0;
        H_feat = {};
        vis_feat_new = [];
        for j = 1:M
            y = Pose(1:3, 1:3, i)' * (feature(1:3, j) - Pose(:, 4, i));
            zj = y;
            vis = canObserveFeature(Pose(:, :, i), feature(1:3, j), env, range);
            if vis == 1
                zj = zj + noise_feat{j, i};

                visble(j, i) = 1;
                vis_line = [vis_line, Pose(:, 4, i), feature(:, j)];

                rot = x_pre(1:3, 1:3);

                if ~ismember(j, vis_feat)
%                         z_new = [z_new; zj];
                    z_new_est = [z_new_est; zj];
                    vis_feat_new = [vis_feat_new; j];
                    num_vis = num_vis + 1;
                else
                    id = find(vis_feat == j);
                    delta = x_pre(:, 4+id) - x_pre(:, 4);
                    y = rot' * delta;
                    z = [z; zj];
                    z_est = [z_est; y];

                    Hij = [rot'*skew(delta), -rot', rot'];
                    H_feat{i, j} = Hij;
                    k = k + 1;
                end
                else
                visble(j, i) = 0;
                % unvis_line = [unvis_line, Pose(:, 4, i), feature(:, j)];
                num_unseen = num_unseen + 1;
            end
        end
%         N_ = sparse(diag(z_est.^2) * diag(repmat(sigma_feat2, k, 1)));
        % N_ = sparse(diag(z.^2) * sigma_r^2);
        N_ = sparse(diag(repmat(sigma_feat2, k, 1)));
        [K, H] = KF_gain(P_pre, N_, visble(:, i), M, H_feat, i, vis_feat);
        [x, P] = KF_update(x_pre, K, z, H, P_pre, z_est, z_new_est, sigma_feat2);

        X_all{i} = x;
        Z{i} = [z; z_new_est];
        xr = [xr, x(:, 4)];
        traceP_all = [traceP_all trace(P)];

        vis_feat = [vis_feat; vis_feat_new];
        if step_vis == 0 && length(vis_feat) == M
            step_vis = i;
        end
        
        
        if vizCfg.enableFigure1 && ~vizCfg.drawOnlyFinal
            updateFigure1Handles(hVis, feature, Pose, vis_line, unvis_line, xr, x, P, vis_feat, M, i, N_elipse, vizCfg);
        end
    end
    %     axis([0 5 0 15.5]);
    %     pause(0.5);
    if record == 1 && ~vizCfg.drawOnlyFinal
        F(i) = getframe(f);
        writeVideo(video, F(i));
        F2(i) = getframe(fig2);
        writeVideo(video2, F2(i));
    end
    if vizCfg.realtime
        doRefresh = (mod(i, max(1, vizCfg.updateEveryK)) == 0) || (i == N);
        if doRefresh
            drawnow limitrate;
            if vizCfg.pauseSec > 0
                pause(vizCfg.pauseSec);
            end
        end
    end
    r=x(1:3, 1:3);
    r_gt=Pose(1:3, 1:3, i);
    dw = so3_log(r*r_gt');
    dv = x(:, 4) - Pose(:, 4, i);
    dP=[dw;dv];
     
    if i == 1
        % Initial pose covariance is zero (pose known): NEES undefined.
        NEES_orientation = [NEES_orientation; NaN];
        NEES_position = [NEES_position; NaN];
        NEES_pose = [NEES_pose; NaN];
    else
        NEES_orientation = [NEES_orientation; dw'*(P(1:3, 1:3)\dw)/3];
        NEES_position = [NEES_position; dv'*(P(4:6, 4:6)\dv)/3];
        NEES_pose = [NEES_pose; dP'*(P(1:6, 1:6)\dP)/6];
    end

    er2_o = [er2_o; norm(dw)];
    er2_p = [er2_p; norm(dv)];
    er2 = [er2; norm(dP)];

    m = length(vis_feat);
    ef = x(:, 5:end) - feature(:, vis_feat);
    ef = reshape(ef, 3*m, 1);
    if m > 0, efk = norm(ef)/sqrt(m); else, efk = NaN; end
    ef2 = [ef2; efk];   % per-step RMS feature error over the m mapped features (NaN if none)
    % invcov_f = eye(3*m)/P(7:end, 7:end);
    % NEES_f = [NEES_f; ef'*invcov_f*ef/3/m];
    NEES_fj = 0;
    for j = 1:M
        if ismember(j, vis_feat)
            id = find(vis_feat == j);
            efj = x(:, 4+id) - feature(:, j);
            invcov_f = eye(3)/P(6+3*id-2:6+3*id, 6+3*id-2:6+3*id);
            NEES_fj = NEES_fj + efj'*invcov_f*efj/3/m;
        end
    end
    NEES_f = [NEES_f; NEES_fj];
end

% u
traceP = trace(P);
% num_vis % suppress console echo (batch)
% step_vis
ero_max = max(er2_o);
erp_max = max(er2_p);
er_max = max(er2);
ero_ave = sum(er2_o)/length(er2_o);
erp_ave = sum(er2_p)/length(er2_p);
er_ave = sum(er2)/length(er2);
ef_max = max(ef2, [], 'omitnan');
ef_ave = mean(ef2, 'omitnan');
% Run-level RMSE over all time steps.
rmse_o = sqrt(mean(er2_o.^2));
rmse_p = sqrt(mean(er2_p.^2));
rmse_f = sqrt(mean(ef2.^2, 'omitnan'));
total_runtime_sec = toc(tTotalStart);
% Ground-truth exploration completeness (evaluation only; includes the last pose).
sensedMask = updateSensedMask(sensedMask, Pose(:, :, end), range, env, planningState, mapCfg);
explM = explorationMetrics(sensedMask, explRef, vis_feat);
explCov = explM.explCov;           % sensed fraction of reachable free space
featCov = explM.featCov;           % observed fraction of observable features
nReachable = explM.nReachable;
nObservable = explM.nObservable;
[coverageStats, gtMapState] = computeCoverageStats(planningState, env); %#ok<NASGU>
coverage_known_ratio = coverageStats.coverage_known_ratio;
coverage_true_ratio = coverageStats.coverage_true_ratio;
free_space_covered_ratio = coverageStats.free_space_covered_ratio;
known_classification_accuracy = coverageStats.known_classification_accuracy;
% disp(coverageStats); % suppress console (batch)

save([resultDir '/' num2str(index) resultStem num2str(op) num2str(explore) num2str(id_f) '.mat'],...
    'i', 'N', 'visble', 'x', 'vis_feat', ...
        'u', 'num_unseen', 'step_vis', 'num_vis', 't',...
        'er2_o', 'er2_p', 'er2', 'ero_max', 'erp_max', 'er_max', 'ero_ave', 'erp_ave', 'er_ave', ...
        'ef2', 'ef_max', 'ef_ave', 'rmse_o', 'rmse_p', 'rmse_f', 'NEES_orientation', 'NEES_position', 'NEES_pose', 'NEES_f', ...
        'total_runtime_sec', ...
        'endReason', 'stallCfg', 'stallReplanLog', 'explCov', 'featCov', 'nReachable', 'nObservable', ...
        'scoreMode', ...
        'coverageStats', 'coverage_known_ratio', 'coverage_true_ratio', ...
        'free_space_covered_ratio', 'known_classification_accuracy');

if vizCfg.enableFigure1
    figure(1)
    if vizCfg.drawOnlyFinal || ~isfield(hVis, 'hfg')
        hVis = initFigure1Handles(feature, Pose, vis_line, unvis_line, xr, x, P, vis_feat, M, N_elipse, env, vizCfg);
    end
    updateFigure1Handles(hVis, feature, Pose, vis_line, unvis_line, xr, x, P, vis_feat, M, i-1, N_elipse, vizCfg);
    savefig(['fig/' num2str(index) resultStem num2str(op) num2str(explore) num2str(id_f) '.fig']);
end
if vizCfg.enableFigure2
    if vizCfg.drawOnlyFinal || ~isfield(hMap2, 'h_unknown')
        hMap2 = initFigure2Handles(planningState);
    end
    updateFigure2Handles(hMap2, planningState, planningCfg, goals, goal, x(:, 4));
    savefig(['fig/' num2str(index) resultStem num2str(op) num2str(explore) num2str(id_f) '_env.fig']);
end


if record == 1
    close(video);
    close(video2);
end

end

function [stats, gtMapState] = computeCoverageStats(planningState, env)
% mapState convention: 0 unknown, 1 free, -1 occupied
estMap = planningState.mapState;
sz = size(estMap);

[ix, iy, iz] = ndgrid(1:sz(1), 1:sz(2), 1:sz(3));
xw = planningState.goalx(ix(:));
yw = planningState.goaly(iy(:));
zw = planningState.goalz(iz(:));

gtOcc = false(numel(xw), 1);
for k = 1:numel(xw)
    [vx, vy, vz, ok] = worldToEnvIndex([xw(k); yw(k); zw(k)], env);
    if ok
        gtOcc(k) = env.occ(vx, vy, vz);
    else
        gtOcc(k) = true; % outside env -> occupied (conservative)
    end
end

gtMapState = int8(ones(sz));
gtMapState(gtOcc) = int8(-1);

knownMask = (estMap ~= 0);
correctMask = knownMask & (estMap == gtMapState);
trueFreeMask = (gtMapState == 1);
coveredTrueFreeMask = (estMap == 1) & trueFreeMask;

stats = struct();
stats.total_cells = numel(estMap);
stats.known_cells = nnz(knownMask);
stats.correct_known_cells = nnz(correctMask);
stats.coverage_known_ratio = nnz(knownMask) / numel(estMap);
stats.coverage_true_ratio = nnz(correctMask) / numel(estMap);
stats.known_classification_accuracy = nnz(correctMask) / max(1, nnz(knownMask));
stats.free_space_covered_ratio = nnz(coveredTrueFreeMask) / max(1, nnz(trueFreeMask));
end

function [ix, iy, iz, ok] = worldToEnvIndex(p, env)
ix = round((p(1) - env.x(1)) / env.res) + 1;
iy = round((p(2) - env.y(1)) / env.res) + 1;
iz = round((p(3) - env.z(1)) / env.res) + 1;
ok = ix >= 1 && ix <= numel(env.x) && ...
     iy >= 1 && iy <= numel(env.y) && ...
     iz >= 1 && iz <= numel(env.z);
end

function hMap2 = initFigure2Handles(planningState)
goalx = planningState.goalx;
goaly = planningState.goaly;
goalz = planningState.goalz;

figure(2); clf;
hold on; grid on; view(3);
xlabel('x'); ylabel('y'); zlabel('z');
title('Planning Map / Frontier / Path');

hMap2 = struct();
hMap2.h_unknown = plot3(nan, nan, nan, '.', 'Color', [0.95 0.85 0.10], 'MarkerSize', 6);
hMap2.h_occ = plot3(nan, nan, nan, '.', 'Color', [0.85 0.15 0.15], 'MarkerSize', 8);
hMap2.h_free = plot3(nan, nan, nan, '.', 'Color', [0.20 0.55 0.95], 'MarkerSize', 6);
hMap2.h_frontier = plot3(nan, nan, nan, 'co', 'MarkerSize', 4, 'LineWidth', 0.8);
hMap2.h_path = plot3(nan, nan, nan, 'm-', 'LineWidth', 1.4);
hMap2.h_goal = plot3(nan, nan, nan, 'yo', 'MarkerFaceColor', 'y', 'MarkerSize', 8);
hMap2.h_robot = plot3(nan, nan, nan, 'kp', 'MarkerFaceColor', 'k', 'MarkerSize', 10);
legend({'unknown', 'occupied', 'free', 'frontier', 'path', 'goal', 'robot'}, 'Location', 'best');
axis([min(goalx) max(goalx) min(goaly) max(goaly) min(goalz) max(goalz)]);
set(gca, 'FontSize', 14);
end

function updateFigure2Handles(hMap2, planningState, planningCfg, goals, goal, robotPos)
figure(2);
mapState = planningState.mapState;
goalx = planningState.goalx;
goaly = planningState.goaly;
goalz = planningState.goalz;

[iu, ju, ku] = ind2sub(size(mapState), find(mapState == 0));
[io, jo, ko] = ind2sub(size(mapState), find(mapState == -1));
[ifr, jfr, kfr] = ind2sub(size(mapState), find(mapState == 1));

xu = goalx(iu); yu = goaly(ju); zu = goalz(ku);
xo = goalx(io); yo = goaly(jo); zo = goalz(ko);
xf = goalx(ifr); yf = goaly(jfr); zf = goalz(kfr);

[~, fx, fy, fz] = computeFrontierMaskFromMap(mapState, planningCfg);
if isempty(fx)
    xfr = nan; yfr = nan; zfr = nan;
else
    xfr = goalx(fx); yfr = goaly(fy); zfr = goalz(fz);
end

set(hMap2.h_unknown, 'XData', xu, 'YData', yu, 'ZData', zu);
set(hMap2.h_occ, 'XData', xo, 'YData', yo, 'ZData', zo);
set(hMap2.h_free, 'XData', xf, 'YData', yf, 'ZData', zf);
set(hMap2.h_frontier, 'XData', xfr, 'YData', yfr, 'ZData', zfr);

if ~isempty(goals)
    set(hMap2.h_path, 'XData', goals(1, :), 'YData', goals(2, :), 'ZData', goals(3, :), 'Visible', 'on');
else
    set(hMap2.h_path, 'XData', nan, 'YData', nan, 'ZData', nan, 'Visible', 'off');
end

if ~isempty(goal)
    set(hMap2.h_goal, 'XData', goal(1), 'YData', goal(2), 'ZData', goal(3), 'Visible', 'on');
else
    set(hMap2.h_goal, 'XData', nan, 'YData', nan, 'ZData', nan, 'Visible', 'off');
end

if nargin >= 6 && ~isempty(robotPos)
    robotPos = robotPos(:);
    if numel(robotPos) >= 3
        set(hMap2.h_robot, 'XData', robotPos(1), 'YData', robotPos(2), 'ZData', robotPos(3), 'Visible', 'on');
    else
        set(hMap2.h_robot, 'XData', nan, 'YData', nan, 'ZData', nan, 'Visible', 'off');
    end
end
end

function [frontierMask, fx, fy, fz] = computeFrontierMaskFromMap(mapState, planningCfg)
freeMask = (mapState == 1);
unknownMask = (mapState == 0);

if strcmpi(planningCfg.mode, '2d')
    zSel = planningCfg.zLayer;
    neigh2 = [0 1 0; 1 0 1; 0 1 0];
    frontier2 = freeMask(:, :, zSel) & (conv2(double(unknownMask(:, :, zSel)), neigh2, 'same') > 0);
    frontierMask = false(size(mapState));
    frontierMask(:, :, zSel) = frontier2;
    [fx, fy] = find(frontier2);
    fz = zSel * ones(size(fx));
else
    K = zeros(3, 3, 3);
    K(2,2,1) = 1; K(2,2,3) = 1;
    K(2,1,2) = 1; K(2,3,2) = 1;
    K(1,2,2) = 1; K(3,2,2) = 1;
    frontierMask = freeMask & (convn(double(unknownMask), K, 'same') > 0);
    [fx, fy, fz] = ind2sub(size(frontierMask), find(frontierMask));
end
end

function tf = isWaypointReached(robotPos, waypoint, navCfg)
if isempty(waypoint)
    tf = true;
    return;
end
robotPos = robotPos(:);
waypoint = waypoint(:);
dxy = norm(robotPos(1:2) - waypoint(1:2));
dz = abs(robotPos(3) - waypoint(3));
if navCfg.require3D
    tf = (dxy <= navCfg.reachXY) && (dz <= navCfg.reachZ);
else
    tf = (dxy <= navCfg.reachXY);
end
end

function idxReached = findFurthestReachedWaypoint(robotPos, goals, startIdx, navCfg)
idxReached = startIdx - 1;
if isempty(goals)
    return;
end
for k = startIdx:size(goals, 2)
    if isWaypointReached(robotPos, goals(:, k), navCfg)
        idxReached = k;
    end
end
end

function hVis = initFigure1Handles(feature, Pose, vis_line, unvis_line, xr, x, P, vis_feat, M, N_elipse, env, vizCfg)
figure(1);
hold on; grid on; view(3);
hVis.hfg = plot3(feature(1, :), feature(2, :), feature(3, :), 'p', 'color', [0 176 80]/250, 'MarkerFaceColor', [0 176 80]/250, 'MarkerSize', 12);
hVis.hrg = plot3(squeeze(Pose(1, 4, :)), squeeze(Pose(2, 4, :)), squeeze(Pose(3, 4, :)), 'k+-', 'MarkerSize', 8);
hVis.hr = plot3(xr(1, :), xr(2, :), xr(3, :), 'b.-', 'MarkerSize', 10);
hVis.hf = plot3(x(1, 5:end), x(2, 5:end), x(3, 5:end), 'r*', 'MarkerSize', 8);
hVis.hvis = plot3(0, 0, 0, '-g', 'LineWidth', 1.2);
hVis.hunvis = plot3(0, 0, 0, '--y', 'LineWidth', 1.0);
hVis.hrexy = plot3(nan, nan, nan, '.b', 'MarkerSize', 0.5);
hVis.hrexz = plot3(nan, nan, nan, '.b', 'MarkerSize', 0.5);
hVis.hrezy = plot3(nan, nan, nan, '.b', 'MarkerSize', 0.5);
hVis.hfexy = plot3(nan, nan, nan, '.k', 'MarkerSize', 0.5);
hVis.hfexz = plot3(nan, nan, nan, '.k', 'MarkerSize', 0.5);
hVis.hfezy = plot3(nan, nan, nan, '.k', 'MarkerSize', 0.5);
[hVis.hqX, hVis.hqY, hVis.hqZ] = drawBodyAxes(x(:, 4), x(1:3, 1:3), 0.8);
if vizCfg.enableFigure1
    plotVoxelIsoSurface(env.occ, env.x, env.y, env.z, [0.10, 0.45, 0.95], 0.08);
end
set(gca, 'FontSize', 20);
axis([-1 21 -1 21 -0.5 4.5]);   % id_f = 22
xlabel("X(m)"); ylabel("Y(m)"); zlabel("Z(m)");
set(gcf, 'unit', 'normalized', 'position', [0, 0, 0.65, 0.85], 'color', 'w');
updateFigure1Handles(hVis, feature, Pose, vis_line, unvis_line, xr, x, P, vis_feat, M, 1, N_elipse, vizCfg);
end

function updateFigure1Handles(hVis, feature, Pose, vis_line, unvis_line, xr, x, P, vis_feat, M, i, N_elipse, vizCfg)
figure(1);
set(hVis.hfg, 'XData', feature(1, :), 'YData', feature(2, :), 'ZData', feature(3, :));
set(hVis.hrg, 'XData', squeeze(Pose(1, 4, :)), 'YData', squeeze(Pose(2, 4, :)), 'ZData', squeeze(Pose(3, 4, :)));
set(hVis.hr, 'XData', xr(1, :), 'YData', xr(2, :), 'ZData', xr(3, :));
set(hVis.hf, 'XData', x(1, 5:end), 'YData', x(2, 5:end), 'ZData', x(3, 5:end));
if ~isempty(vis_line), set(hVis.hvis, 'XData', vis_line(1, :), 'YData', vis_line(2, :), 'ZData', vis_line(3, :)); else, set(hVis.hvis, 'XData', nan, 'YData', nan, 'ZData', nan); end
if ~isempty(unvis_line), set(hVis.hunvis, 'XData', unvis_line(1, :), 'YData', unvis_line(2, :), 'ZData', unvis_line(3, :)); else, set(hVis.hunvis, 'XData', nan, 'YData', nan, 'ZData', nan); end
rexy = plot_elipse(xr(1:2, i), P(4:5, 4:5));
set(hVis.hrexy, 'XData', rexy(1, :), 'YData', rexy(2, :), 'ZData', xr(3, i) * ones(1, N_elipse));
rezy = plot_elipse(xr(1:2:3, i), P(4:2:6, 4:2:6));
set(hVis.hrezy, 'XData', rezy(1, :), 'YData', xr(2, i) * ones(1, N_elipse), 'ZData', rezy(2, :));
rexz = plot_elipse(xr(2:3, i), P(5:6, 5:6));
set(hVis.hrexz, 'XData', xr(1, i) * ones(1, N_elipse), 'YData', rexz(1, :), 'ZData', rexz(2, :));
updateBodyAxes(hVis.hqX, hVis.hqY, hVis.hqZ, x(:, 4), x(1:3, 1:3), 0.8);

fexy = []; fexz = []; fezy = []; xy = []; xz = []; yz = [];
for jj = 1:M
    if ismember(jj, vis_feat)
        j = find(vis_feat == jj, 1);
        fejxy = plot_elipse(feature(1:2, jj), P(4 + 3*j - 2:4 + 3*j - 1, 4 + 3*j - 2:4 + 3*j - 1));
        fexy = [fexy, fejxy]; %#ok<AGROW>
        xy = [xy, feature(3, jj) * ones(1, N_elipse)]; %#ok<AGROW>
        fejxz = plot_elipse(feature(1:2:3, jj), P(4 + 3*j - 2:2:4 + 3*j, 4 + 3*j - 2:2:4 + 3*j));
        fexz = [fexz, fejxz]; %#ok<AGROW>
        xz = [xz, feature(2, jj) * ones(1, N_elipse)]; %#ok<AGROW>
        fejzy = plot_elipse(feature(2:3, jj), P(4 + 3*j - 1:4 + 3*j, 4 + 3*j - 1:4 + 3*j));
        fezy = [fezy, fejzy]; %#ok<AGROW>
        yz = [yz, feature(1, jj) * ones(1, N_elipse)]; %#ok<AGROW>
    end
end
if isempty(fexy)
    set(hVis.hfexy, 'XData', nan, 'YData', nan, 'ZData', nan);
    set(hVis.hfexz, 'XData', nan, 'YData', nan, 'ZData', nan);
    set(hVis.hfezy, 'XData', nan, 'YData', nan, 'ZData', nan);
else
    set(hVis.hfexy, 'XData', fexy(1, :), 'YData', fexy(2, :), 'ZData', xy);
    set(hVis.hfexz, 'XData', fexz(1, :), 'YData', xz, 'ZData', fexz(2, :));
    set(hVis.hfezy, 'XData', yz, 'YData', fezy(1, :), 'ZData', fezy(2, :));
end
end

function [hqX, hqY, hqZ] = drawBodyAxes(pos, Rwb, axisLength)
u = Rwb * [axisLength; 0; 0];
v = Rwb * [0; axisLength; 0];
w = Rwb * [0; 0; axisLength];
hqX = quiver3(pos(1), pos(2), pos(3), u(1), u(2), u(3), 0, 'r', 'LineWidth', 1.5);
hqY = quiver3(pos(1), pos(2), pos(3), v(1), v(2), v(3), 0, 'm', 'LineWidth', 1.5);
hqZ = quiver3(pos(1), pos(2), pos(3), w(1), w(2), w(3), 0, 'c', 'LineWidth', 1.5);
end

function updateBodyAxes(hqX, hqY, hqZ, pos, Rwb, axisLength)
u = Rwb * [axisLength; 0; 0];
v = Rwb * [0; axisLength; 0];
w = Rwb * [0; 0; axisLength];
set(hqX, 'XData', pos(1), 'YData', pos(2), 'ZData', pos(3), 'UData', u(1), 'VData', u(2), 'WData', u(3));
set(hqY, 'XData', pos(1), 'YData', pos(2), 'ZData', pos(3), 'UData', v(1), 'VData', v(2), 'WData', v(3));
set(hqZ, 'XData', pos(1), 'YData', pos(2), 'ZData', pos(3), 'UData', w(1), 'VData', w(2), 'WData', w(3));
end
