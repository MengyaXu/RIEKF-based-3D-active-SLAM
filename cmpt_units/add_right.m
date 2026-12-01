function x = add_right(x, s)
s_theta = s(1:3);
s_p = s(4:6);
sizeS = size(s, 1);
k = (sizeS - 6) / 3;

expS = so3_exp(s_theta);

xr = expS * x(:, 4) + jaco(-s_theta) * s_p;

xf = zeros(3, 0);
if k >= 1
    s_l = reshape(s(7:end), 3, k);
    xf = expS * x(:, 5:end) + jaco(-s_theta) * s_l;
end
r=x(1:3, 1:3);
x_R = expS * r;
x = [x_R, xr, xf];
end

