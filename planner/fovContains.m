function ok = fovContains(local, env)
%FOVCONTAINS True if a body-frame direction lies in env.sensorFov (same convention as
%   canObserveFeature: az = atan2(y, x), el = atan2(z, x), local x > 0 checked by caller).
%   A 180x180 FOV (front hemisphere) needs no extra check.
ok = true;
if ~isstruct(env) || ~isfield(env, 'sensorFov') || isempty(env.sensorFov)
    return;
end
f = env.sensorFov;
if f.hFovDeg >= 180 && f.vFovDeg >= 180
    return;
end
az = atan2(local(2), local(1));
el = atan2(local(3), local(1));
ok = abs(az) <= deg2rad(0.5 * f.hFovDeg) && abs(el) <= deg2rad(0.5 * f.vFovDeg);
end
