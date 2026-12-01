function [goal, goalID, goals, info] = selectFrontierGoal_util(planningState, X, P, planningCfg, sigma_r, vis_feat, range, backend, utilCfg)
%SELECTFRONTIERGOAL_UTIL Integrated-exploration utility baseline (Makarenko et al. 2002).
%   Makarenko, Williams, Bourgault, Durrant-Whyte, "An experiment in integrated
%   exploration", IROS 2002. Each candidate destination f is scored by
%
%       U(f) = wI*norm(U_I(f)) + wN*norm(U_N(f)) + wL*norm(U_L(f)),   goal = argmax U
%
%   (Eq. 5 of the paper; utilities min-max normalized, weights set to unity as in the
%   paper; the frontier module of this work uses the same normalization and weights).
%     U_I(f) : information utility. Candidates and information gain are those of the
%              frontier module of this paper (selectFrontierGoal), kept identical for
%              a controlled comparison: unknown voxels in the (2r+1)^3 window around f.
%     U_N(f) : navigation utility, U_N = -(grid path length to f)          (Eq. 3)
%     U_L(f) : localizability, U_L = -log det(P_vv^k) (entropy up to constants, Eq. 4).
%              P_vv^k is the vehicle covariance after k stationary observations of the
%              mapped features visible from f, starting from a "teleported" vehicle with
%              zero information and the marginal covariance P_om of those features,
%              cross-covariances set to zero (Eqs. 8-12). Computed in information form
%              in the standard (EKF) error coordinates: a RIEKF covariance is first mapped
%              with riToStd, because with zero vehicle-landmark correlation the rotation
%              is unobservable in right-invariant coordinates (its H column is zero).
%              Visibility: range and line of sight in the planning map, all directions
%              (the robot performs a 360-deg sweep at each destination, step 6 of the
%              paper). A destination from which the pose is unobservable gets the
%              worst localizability. utilCfg.metric = 'trace' replaces log det by the
%              trace (sensitivity variant, not the paper's definition).
%   The robot follows the A* path to the chosen destination without action-level
%   uncertainty terms; the caller performs the 360-deg sweep on arrival.
%
%   backend : 'riekf' or 'ekf' (must match the SLAM backend that produced X, P)
%   utilCfg : wI [planningCfg.wInfo], wN [planningCfg.wDist], wL [1], k [10],
%             metric ['logdet']. wI and wN default to the weights of the frontier
%             module, so the only difference to it is the localizability term.

if nargin < 9, utilCfg = struct(); end
d = struct('wI', planningCfg.wInfo, 'wN', planningCfg.wDist, 'wL', 1.0, 'k', 10, 'metric', 'logdet');
fn = fieldnames(d);
for k = 1:numel(fn)
    if ~isfield(utilCfg, fn{k}) || isempty(utilCfg.(fn{k}))
        utilCfg.(fn{k}) = d.(fn{k});
    end
end

goal = []; goalID = []; goals = [];
info = struct('candPts', [], 'U', [], 'I', [], 'N', [], 'L', [], 'numFrontier', 0);

[~, ~, ~, dbg] = selectFrontierGoal(planningState, X(:, 4), planningCfg);
info.numFrontier = dbg.numFrontier;
info.numDeferredFrontier = dbg.numDeferredFrontier;
if ~isfield(dbg, 'score') || isempty(dbg.score)
    return;
end

% Candidates: all reachable frontier voxels, as in the frontier module.
sel = 1:numel(dbg.infoGain);

% Map covariance in standard error coordinates.
if strcmpi(backend, 'riekf')
    T = riToStd(X);
    Pstd = T * P * T';
else
    Pstd = P;
end
Pstd = (Pstd + Pstd') / 2;

Lval = nan(1, numel(sel));
for c = 1:numel(sel)
    f = dbg.frontPts(:, sel(c));
    visIdx = visibleMappedIdx(f, X(:, 5:end), planningState, range);
    Lval(c) = localizability(f, X(:, 5:end), Pstd, visIdx, sigma_r, utilCfg.k, utilCfg.metric);
end
% Unobservable destinations get the worst finite value (or all equal if none observable).
if any(isfinite(Lval))
    Lval(~isfinite(Lval)) = max(Lval(isfinite(Lval))) + 1;
else
    Lval(:) = 0;
end

UI = dbg.infoGain(sel);
UN = -dbg.distCost(sel);
UL = -Lval;
U = utilCfg.wI * normalizeSafe(UI) + utilCfg.wN * normalizeSafe(UN) + utilCfg.wL * normalizeSafe(UL);

[~, ord] = sort(U, 'descend');
for o = ord
    gid = dbg.frontIds(:, sel(o));
    wp = planPathGrid(planningState, X(:, 4), gid, planningCfg, 1);
    if ~isempty(wp)
        goalID = gid;
        goal = dbg.frontPts(:, sel(o));
        goals = wp;
        break;
    end
end
info.candPts = dbg.frontPts(:, sel);
info.U = U; info.I = UI; info.N = -UN; info.L = Lval;
end

%% ------------------------------------------------------------------------
function L = localizability(f, featPos, Pstd, visIdx, sigma_r, k, metric)
% Teleported-vehicle localizability (Makarenko et al. 2002, Eqs. 8-12), standard
% error coordinates [dtheta; dx; df], world-frame rotation error. Observation of
% feature l from a vehicle at f: z = R'(f_l - x); with isotropic noise the result does
% not depend on the vehicle heading, so R = I is used.
L = inf;
nv = numel(visIdx);
if nv == 0
    return;
end
H = zeros(3 * nv, 6 + 3 * nv);
cols = zeros(1, 3 * nv);
for a = 1:nv
    id = visIdx(a);
    rows = 3*a - 2:3*a;
    H(rows, 1:3) = skew(featPos(:, id) - f);   % d z / d dtheta
    H(rows, 4:6) = -eye(3);                    % d z / d dx
    H(rows, 6 + (3*a - 2:3*a)) = eye(3);       % d z / d df_l
    cols(3*a - 2:3*a) = 6 + 3*id - 2:6 + 3*id;
end
Pom = Pstd(cols, cols);                        % marginal covariance of visible features
Lambda = (k / sigma_r^2) * (H' * H);           % k observations, R = sigma_r^2 I
Lambda(7:end, 7:end) = Lambda(7:end, 7:end) + inv(Pom);   % prior: zero vehicle info
Lvv = Lambda(1:6, 1:6);
Lvm = Lambda(1:6, 7:end);
Lmm = Lambda(7:end, 7:end);
S = Lvv - Lvm * (Lmm \ Lvm');                 % vehicle information (Schur complement)
S = (S + S') / 2;
if rcond(S) < 1e-12
    return;                                    % pose not observable from f
end
Pvv = inv(S);
if strcmpi(metric, 'trace')
    L = trace(Pvv);
else
    [Rc, pd] = chol((Pvv + Pvv') / 2);
    if pd ~= 0
        return;
    end
    L = 2 * sum(log(diag(Rc)));
end
end

function y = normalizeSafe(x)
x = double(x(:)');
if isempty(x) || abs(max(x) - min(x)) < eps
    y = zeros(size(x));
else
    y = (x - min(x)) ./ (max(x) - min(x));
end
end

function idx = visibleMappedIdx(p, featPos, planningState, range)
% Mapped features within range and line of sight of p in the planning map, any
% direction (360-deg sweep at the destination). Returns state indices (1..m).
idx = [];
for i = 1:size(featPos, 2)
    dist = norm(featPos(:, i) - p);
    if dist < range(1) || dist > range(2)
        continue;
    end
    if segmentFreeInMap(p, featPos(:, i), planningState)
        idx(end + 1) = i; %#ok<AGROW>
    end
end
end

function ok = segmentFreeInMap(p0, p1, planningState)
ok = false;
dvec = p1 - p0;
dist = norm(dvec);
if dist < eps
    ok = true;
    return;
end
res = min([abs(diff(planningState.goalx(1:2))), abs(diff(planningState.goaly(1:2))), ...
    abs(diff(planningState.goalz(1:2)))]);
t = 0:0.5 * res:dist;
if t(end) ~= dist, t = [t, dist]; end
u = dvec / dist;
sz = size(planningState.mapState);
for k = 2:numel(t) - 1
    pt = p0 + t(k) * u;
    [~, ix] = min(abs(planningState.goalx - pt(1)));
    [~, iy] = min(abs(planningState.goaly - pt(2)));
    [~, iz] = min(abs(planningState.goalz - pt(3)));
    if ix < 1 || ix > sz(1) || iy < 1 || iy > sz(2) || iz < 1 || iz > sz(3)
        return;
    end
    if planningState.mapState(ix, iy, iz) == -1
        return;
    end
end
ok = true;
end
