function [vBest, debugInfo] = getV_EKF_allvisible(x, P, Q, goal, explore, sigma_r, vis_feat, M, scoreMode)
%GETV_EKF_ALLVISIBLE Lightweight getV benchmark for all-visible landmarks.
%   Removes collision, frontier map, and visibility checks. Every known landmark
%   is treated as visible for virtual covariance scoring.
%   For timing only: each sampled action is evaluated directly inside the
%   main loop with predict + update, without goal sorting or shortlist logic.

if nargin < 5 || isempty(explore), explore = 0; end %#ok<NASGU>
if nargin < 6 || isempty(sigma_r), sigma_r = 0.01; end
if nargin < 7 || isempty(vis_feat), vis_feat = (1:M).'; end
if nargin < 9 || isempty(scoreMode), scoreMode = 'trace'; end

debugInfo = struct('nSampled', 0, 'nShortlist', 0, 'nEvaluated', 0);
vBest = [0; 0; pi/3; 0; 0; 0];
bestObj = inf;

rr = 0;
rp = 0;
ry = pi/3;
dx = 0:0.4:0.8;
dy = 0;
dz = -0.1:0.1:0.1;

% rr = 0;
% rp = 0;
% ry = pi/3;
% dx = 0.4;
% dy = 0;
% dz = 0.1;

k = numel(vis_feat);
if k > 0
    N_ = spdiags(repmat(sigma_r^2, 3 * k, 1), 0, 3 * k, 3 * k);
else
    N_ = sparse(0, 0);
end

for ir = 1:numel(rr)
    for ip = 1:numel(rp)
        for iy = 1:numel(ry)
            ru = eul2rotm([ry(iy), rp(ip), rr(ir)]);
            for ix = 1:numel(dx)
                for iy2 = 1:numel(dy)
                    for iz = 1:numel(dz)
                        vxyz = ru * [dx(ix); dy(iy2); dz(iz)];
                        u = [rr(ir); rp(ip); ry(iy); vxyz];
                        if sum(abs(u)) < eps
                            continue;
                        end

                        debugInfo.nSampled = debugInfo.nSampled + 1;
                        [P_pre, x_pre] = predict(2, u, Q, P, x, zeros(6, 1));
                        if k > 0
                            [H, ~] = buildEKFAllVisibleLinearization(x_pre);
                            K = P_pre * H' / (H * P_pre * H' + N_);
                            nState = size(P_pre, 1);
                            IKH = eye(nState) - K * H;
                            P_post = IKH * P_pre * IKH' + K * N_ * K';
                            obj = covarianceObjective(P_post, scoreMode);
                        else
                            obj = covarianceObjective(P_pre, scoreMode);
                        end

                        debugInfo.nEvaluated = debugInfo.nEvaluated + 1;
                        if obj < bestObj
                            bestObj = obj;
                            vBest = u;
                        end
                    end
                end
            end
        end
    end
end
end
