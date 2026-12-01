function [x,P]=RIEKF_update(x_pre,K,z,H,P_pre,z_est, z_new_est, sigma_feat2)

dx = K*(z-z_est);
if isempty(dx)
    x = x_pre;
else
    x = add_right(x_pre, dx);
end

% Posterior covariance: Joseph form (numerically symmetric PSD; avoids "too optimistic" (I-KH)*P_pre).
n = size(P_pre, 1);
if isempty(z)
    P = P_pre;
else
    nv = numel(sigma_feat2);
    % Matches caller N_ = diag(repmat(sigma_feat2, k, 1)), length(z) == 3*k (see RIEKF_gain).
    N_meas = diag(repmat(sigma_feat2(:), numel(z) / nv, 1));
    IKH = eye(n) - K * H;
    P = IKH * P_pre * IKH' + K * N_meas * K';
end






P=(P+P')/2;

r=x(1:3, 1:3);
x_length = 3*(size(x, 2)-2);
k_new = length(z_new_est) / 3;
if k_new <= 0
    return;
end

xf = repmat(x(:, 4), 1, k_new) + r * reshape(z_new_est, 3, k_new);
x = [x, xf];

% New landmark covariance (legacy block form used with this RIEKF parameterization).
P11=P(1:3,1:3);
P12=P(1:3,4:end);
P21=P12';
P22=P(4:end,4:end);

M2=zeros(3*k_new,x_length - 3);
Omega = diag(repmat(sigma_feat2, k_new, 1));
R_blk=zeros(3*k_new,3*k_new);
for i=1:k_new
    M2(3*i-2:3*i,1:3)=eye(3);
    R_blk(3*i-2:3*i,3*i-2:3*i)=r;
end

P_new=[P11 P12 P12*M2';...
    P21 P22 P22*M2';...
    M2*P21 M2*P22 M2*P22*M2'+R_blk*Omega*R_blk'];
P=(P_new+P_new')/2;
end