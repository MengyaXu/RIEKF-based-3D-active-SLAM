function [H, z_est] = buildRIEKFAllVisibleLinearization(x_pre)
%BUILDRIEKFALLVISIBLELINEARIZATION Fast RIEKF measurement linearization for all-visible landmarks.
%   Assumes all landmarks already exist in the state and are observed in the
%   same order as `x_pre(:, 5:end)`.

M = size(x_pre, 2) - 4;
if M <= 0
    H = sparse(0, 6);
    z_est = zeros(0, 1);
    return;
end

rot = x_pre(1:3, 1:3);
Rt = rot';
pos = x_pre(:, 4);
feat = x_pre(:, 5:end);
delta = feat - repmat(pos, 1, M);
z_est = reshape(Rt * delta, [], 1);

Hpos = kron(ones(M, 1), -Rt);
Hfeat = kron(speye(M), sparse(Rt));
H = [sparse(3 * M, 3), sparse(Hpos), Hfeat];
end
