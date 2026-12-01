function [P_pre,x_pre]=RIEKF_predict(op, u, Q, P, x, noise_odem)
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
    x_pre = [r*ru_noise, r*(pu + noise_odem(4:6)) + x(1:3, 4), x(:, 5:end)];

    x_pre1 = x_pre;
    F = sparse(eye(6+3*k));

    A = zeros(6+3*k, 6+3*k);
    A(1:3, 1:3) = r;
    A(4:6, 4:6) = r;
    A(4:6, 1:3) = skew(x_pre1(:, 4)) * r;

    for i = 1:k
        A(6+3*i - 2 : 6+3*i, 1:3) = skew(x_pre1(:, 4+i)) * r;
    end
    P_pre = F*P*F' + A*Q*A';
    P_pre = (P_pre + P_pre')/2;

%%
    % A = zeros(6, 6);
    % A(1:3, 1:3) = r;
    % A(4:6, 4:6) = r;
    % A(4:6, 1:3) = skew(x_pre1(:, 4)) * r;
    % C = zeros(3*k+6, 6);
    % for i = 1:k
    %     C(6+3*i - 2 : 6+3*i, 1:3) = skew(x_pre1(:, 4+i)) * r;
    % end
    % Q1 = Q(1:6, 1:6);
    % P_adX_W=[A*Q1*A' A*Q1*C';C*Q1'*A' C*Q1*C'];
    % P_pre = F*P*F' + P_adX_W;
    % P_pre1 = (P_pre + P_pre')/2;

%%
    % F = sparse(eye(6+3*k));
    % j = jaco(-u(1:3));
    % temp = repmat({r}, 1, k+2);
    % A = blkdiag(temp{:});
    % A(4:6, 1:3) = skew(x(:, 4)) * r;
    % 
    % for i = 1:k
    %     A(6 + 3*i - 2 : 6 + 3*i, 1:3) = skew(x(:, 4+i)) * r;
    % end
    % 
    % % B1 = [-j, zeros(3);
    % %     -skew(u(4:6)) * j, -eye(3)];
    % B1 = [eye(3) zeros(3, 3); zeros(3, 3) eye(3)];
    % B = [B1; sparse(3*k, 6)];
    % B = sparse(B);
    % 
    % adA = A*B;
    % P_pre=F*P*F' + adA*Q(1:6,1:6)*adA';
end