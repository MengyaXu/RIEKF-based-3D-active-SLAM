function [x,P]=KF_update(x_pre,K,z,H,P_pre,z_est, z_new_est, sigma_feat2)
Z=z;
ze = z_est;
dx = K*(Z-ze);
if isempty(dx)
    x = x_pre;
else
    dxo = so3_exp(dx(1:3));
    dxp = reshape(dx(4:end), 3, length(dx(4:end))/3);
    x = [dxo*x_pre(1:3, 1:3), dxp + x_pre(1:3, 4:end)];
end

n = size(P_pre, 1);
if isempty(Z)
    P = P_pre;
else
    nv = numel(sigma_feat2);
    N_meas = diag(repmat(sigma_feat2(:), numel(Z) / nv, 1));
    IKH = eye(n) - K * H;
    P = IKH * P_pre * IKH' + K * N_meas * K';
end

P=(P+P')/2;

r=x(1:3, 1:3);
k_new = length(z_new_est) / 3;
if k_new <= 0
    return;
end

xf = repmat(x(:, 4), 1, k_new) + r * reshape(z_new_est, 3, k_new);
x = [x, xf];

% Same augmentation layout as RIEKF_update; error coords follow Euclidean tangent used by KF_gain / predict:
%   δl ≈ -skew(R*z)*δθ + δp + R*n  (world-angle linearization, consistent with prior M2/M3 blocks).
nx = size(P, 1);
Jx = zeros(3 * k_new, nx);
for ii = 1:k_new
    zi = z_new_est(3 * ii - 2:3 * ii);
    Jx(3 * ii - 2:3 * ii, 1:3) = -skew(r * zi);
    Jx(3 * ii - 2:3 * ii, 4:6) = eye(3);
end

Omega = diag(repmat(sigma_feat2(:), k_new, 1));
R_blk = zeros(3 * k_new, 3 * k_new);
for ii = 1:k_new
    R_blk(3 * ii - 2:3 * ii, 3 * ii - 2:3 * ii) = r;
end
Rn = R_blk * Omega * R_blk';

P_aug = [P, P * Jx'; Jx * P, Jx * P * Jx' + Rn];
P = (P_aug + P_aug') / 2;
end