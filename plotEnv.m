function plotEnv(id_f)
%PLOTENV  Plot voxel environment and landmarks.
%
%   Environment: same call as getFeature* (plotVoxelIsoSurface, alpha 0.16).
%   Figure/axes are reset to match getFeature (white fig/axes) so wall transparency matches.
%   Landmarks: same as *_active initFigure1Handles hfg (green pentagram).

if nargin < 1 || isempty(id_f)
    id_f = 34;
end

rootDir = fileparts(mfilename('fullpath'));
addpath(fullfile(rootDir, 'env'));

matPath = fullfile(rootDir, 'env', ['envVoxel' num2str(id_f) '.mat']);
if exist(matPath, 'file') ~= 2
    error('plotEnv:missingFile', 'Cannot find %s', matPath);
end

S = load(matPath, 'env', 'feature');
if ~isfield(S, 'env') || ~isfield(S, 'feature')
    error('plotEnv:badMat', '%s must contain variables env and feature.', matPath);
end
env = S.env;
feature = S.feature;

% Match getFeature* figure setup (white background, clean axes) so transparent
% iso-surface looks the same as right after env generation.
fig = figure(1);
clf(fig, 'reset');
set(fig, 'Color', 'w', 'unit', 'normalized', 'position', [0, 0, 0.65, 0.85]);
hold on;

plotVoxelIsoSurface(env.occ, env.x, env.y, env.z, [0.10, 0.45, 0.95], 0.16);
plot3(feature(1, :), feature(2, :), feature(3, :), 'p', ...
    'color', [0 176 80] / 250, 'MarkerFaceColor', [0 176 80] / 250, 'MarkerSize', 12);

grid on;
view(3);
xlabel('X(m)');
ylabel('Y(m)');
zlabel('Z(m)');
% title(sprintf('envVoxel%d (full, transparent)', id_f), 'Interpreter', 'none');
% legend({'Occupied surface', 'Landmarks'}, 'Location', 'best');
set(gca, 'Color', 'w', 'FontSize', 20);
hold off;
end
