function [H, z_est] = buildEKFAllVisibleLinearization(x_pre)
%BUILDEKFALLVISIBLELINEARIZATION Fast EKF measurement linearization for all-visible landmarks.
%   Assumes all landmarks already exist in the state and are observed in the
%   same order as `x_pre(:, 5:end)`.

M = size(x_pre, 2) - 4;
nState = size(x_pre, 1) * size(x_pre, 2);
if M <= 0
    H = sparse(0, nState);
    z_est = zeros(0, 1);
    return;
end

rot = x_pre(1:3, 1:3);
Rt = rot';
pos = x_pre(:, 4);
feat = x_pre(:, 5:end);
delta = feat - repmat(pos, 1, M);
z_est = reshape(Rt * delta, [], 1);

dx = delta(1, :);
dy = delta(2, :);
dz = delta(3, :);

col1 = Rt(:, 2) * dz - Rt(:, 3) * dy;
col2 = -Rt(:, 1) * dz + Rt(:, 3) * dx;
col3 = Rt(:, 1) * dy - Rt(:, 2) * dx;

Aall = cat(2, reshape(col1, 3, 1, M), reshape(col2, 3, 1, M), reshape(col3, 3, 1, M));
Astack = reshape(permute(Aall, [1, 3, 2]), 3 * M, 3);

Hpos = kron(ones(M, 1), -Rt);
Hfeat = kron(speye(M), sparse(Rt));
H = [sparse(Astack), sparse(Hpos), Hfeat];
end
