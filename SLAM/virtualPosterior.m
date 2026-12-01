function [Ppost, Ppre] = virtualPosterior(backend, xLin, P, u, Q, visIds, vis_feat, sigma_r)
%VIRTUALPOSTERIOR Predicted posterior covariance after candidate action u.
%   Propagation + zero-innovation update, as used for action evaluation in
%   getV_RIEKF_v2 / getV_EKF_v2, but with an explicit linearization point.
%
%   backend  : 'ekf' (standard error, predict/H_EKF) or 'riekf' (right-invariant error)
%   xLin     : 3 x (4+m) state [R, x, f_1..f_m] used as linearization point
%              (the filter's own estimate, or the ground truth for the ideal case)
%   P        : (6+3m) prior covariance, in the coordinates of `backend`
%   u        : 6x1 action [roll; pitch; yaw; v_body]
%   Q        : (6+3m) process noise (only the 6x6 block is non-zero)
%   visIds   : global ids of mapped features expected to be observed after u
%   vis_feat : global ids of mapped features, in state order
%   sigma_r  : measurement std (isotropic, per axis)

switch lower(backend)
    case 'riekf'
        [Ppre, xPre] = RIEKF_predict(2, u, Q, P, xLin, zeros(6, 1));
    case 'ekf'
        [Ppre, xPre] = predict(2, u, Q, P, xLin, zeros(6, 1));
    otherwise
        error('virtualPosterior:backend', 'Unknown backend "%s".', backend);
end
Ppre = full(Ppre);
Ppost = Ppre;
if isempty(visIds)
    return;
end

visIds = sort(visIds(:));
k = numel(visIds);
n = size(Ppre, 1);
H = zeros(3 * k, n);
rot = xPre(1:3, 1:3);
for a = 1:k
    id = find(vis_feat == visIds(a), 1);
    rows = 3*a - 2:3*a;
    cols = 6 + 3*id - 2:6 + 3*id;
    H(rows, 4:6) = -rot';
    H(rows, cols) = rot';
    if strcmpi(backend, 'ekf')
        delta = xPre(:, 4 + id) - xPre(:, 4);
        H(rows, 1:3) = rot' * skew(delta);
    end
end

Nm = sigma_r^2 * eye(3 * k);
K = Ppre * H' / (H * Ppre * H' + Nm);
IKH = eye(n) - K * H;
Ppost = IKH * Ppre * IKH' + K * Nm * K';
Ppost = (Ppost + Ppost') / 2;
end
