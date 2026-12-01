function [V, XrPose, XrEst] = omniActions(Rt, pt, xR, xp)
%OMNIACTIONS Holonomic 4-DoF candidate set (multirotor-like): the body-frame
%   translation direction is sampled independently of the yaw increment, so the robot
%   can move sideways while keeping a heading. u = [0; 0; yaw; translation in body frame].
%   Yaw increments and step lengths match the default (unicycle-like) set.
ry = -pi/3:pi/6:pi/3;           % yaw increments
th = -pi/2:pi/4:pi/2;           % horizontal translation directions in the body frame
step = [0.4 0.8];
dz = -0.1:0.1:0.1;
V = zeros(6, 0);
for iy = 1:numel(ry)
    for it = 1:numel(th)
        for is = 1:numel(step)
            for iz = 1:numel(dz)
                V(:, end + 1) = [0; 0; ry(iy); step(is) * cos(th(it)); step(is) * sin(th(it)); dz(iz)]; %#ok<AGROW>
            end
        end
    end
    for iz = find(dz ~= 0)      % vertical-only moves, as dx = 0 in the default set
        V(:, end + 1) = [0; 0; ry(iy); 0; 0; dz(iz)]; %#ok<AGROW>
    end
end
XrPose = Rt * V(4:6, :) + pt;
XrEst = xR * V(4:6, :) + xp;
end
