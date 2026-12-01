function [feature, M] = getFeature0(M, seed, xyRange, zRange)
%GETFEATURE0 Generate random landmarks without saving any env file.
%   [feature, M] = getFeature0(M)
%   [feature, M] = getFeature0(M, seed)
%   [feature, M] = getFeature0(M, seed, xyRange, zRange)
%
%   feature: 3xM landmark coordinates.
%   Default XY range is [0, 50] x [0, 50].
%   Default Z range is [0, 4].

if nargin < 1 || isempty(M), M = 60; end
if nargin < 2, seed = []; end
if nargin < 3 || isempty(xyRange), xyRange = [0, 50]; end
if nargin < 4 || isempty(zRange), zRange = [0, 4]; end

if numel(xyRange) ~= 2
    error('getFeature0:xyRange', 'xyRange must be [min max].');
end
if numel(zRange) ~= 2
    error('getFeature0:zRange', 'zRange must be [min max].');
end
if M < 0 || M ~= round(M)
    error('getFeature0:M', 'M must be a nonnegative integer.');
end

if ~isempty(seed)
    rng(seed, 'twister');
end

x = xyRange(1) + (xyRange(2) - xyRange(1)) * rand(1, M);
y = xyRange(1) + (xyRange(2) - xyRange(1)) * rand(1, M);
z = zRange(1) + (zRange(2) - zRange(1)) * rand(1, M);

feature = [x; y; z];
end
