function [P_pre,x_pre]=predict(op, u, Q, P, x, noise_odem)
r=x(1:3, 1:3);
k = length(x(1, 5:end));
ru = eul2rotm([u(3) u(2) u(1)]);
pu = u(4:6);
if op == 1  % actual pose
    x_pre = [r*ru, r*pu + x(1:3, 4)];
    P_pre = [];
elseif op == 2  % predict vector
    exp_W = so3_exp(noise_odem(1:3));
    ru_noise = exp_W * ru;
    pu_noise = pu + noise_odem(4:6);
    x_pre = [r*ru_noise, r*pu_noise + x(1:3, 4), x(:, 5:end)];

    % x_pre = [r*ru, r*pu + x(1:3, 4), x(:, 5:end)];

    Fx = [eye(3,3) zeros(3,3);
        -skew(r*pu_noise)  eye(3)];
    F = sparse(blkdiag(Fx, eye(3*k)));
    G = sparse(blkdiag(r, r, zeros(3*k)));
    % G = sparse(blkdiag([r, zeros(3,3); -skew(r*pu_noise), r], zeros(3*k)));
    P_pre=F*P*F' + G*Q*G';
    P_pre = (P_pre + P_pre')/2;
end