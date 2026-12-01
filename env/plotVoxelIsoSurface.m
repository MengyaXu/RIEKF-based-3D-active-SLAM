function plotVoxelIsoSurface(occ, x, y, z, colorRGB, alphaVal)
vol = permute(double(occ), [2, 1, 3]);  % rows->y, cols->x, pages->z
[f, v] = isosurface(vol, 0.5);
if isempty(f) || isempty(v)
    return;
end
vx = interp1(1:numel(x), x, v(:, 1), 'linear', 'extrap');
vy = interp1(1:numel(y), y, v(:, 2), 'linear', 'extrap');
vz = interp1(1:numel(z), z, v(:, 3), 'linear', 'extrap');
p = patch('Faces', f, 'Vertices', [vx, vy, vz]);
set(p, 'FaceColor', colorRGB, 'EdgeColor', 'none', 'FaceAlpha', alphaVal);
camlight headlight;
lighting gouraud;
end