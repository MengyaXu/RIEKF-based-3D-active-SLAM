function T = riToStd(X)
%RITOSTD First-order map from right-invariant error to standard (EKF) error.
%   delta_std = T * e_ri, with
%     delta_theta = e_R
%     delta_x     = e_x - skew(x) * e_R
%     delta_f_j   = e_f_j - skew(f_j) * e_R
%   X is the 3 x (4+m) state [R, x, f_1..f_m] at which the map is evaluated.
%   Covariances convert as P_std = T*P_ri*T',  P_ri = T\P_std/T'.
%   det(T) = 1, hence log det is identical in both coordinates.

m = size(X, 2) - 4;
n = 6 + 3 * m;
T = eye(n);
T(4:6, 1:3) = -skew(X(:, 4));
for j = 1:m
    T(6 + 3*j - 2:6 + 3*j, 1:3) = -skew(X(:, 4 + j));
end
end
