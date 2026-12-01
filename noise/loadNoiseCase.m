function [sigma_head, sigma_odem, sigma_r, noise_odem, noise_feat, meta] = loadNoiseCase(caseId, sigmaPresetId, N, M, options)
%LOADNOISECASE Load or generate reproducible noise for one experiment case.
%   [sigma_head, sigma_odem, sigma_r, noise_odem, noise_feat, meta] = ...
%       loadNoiseCase(caseId, sigmaPresetId, N, M, options)
%
%   Goals:
%   1) Reproducible: deterministic seed from (caseId, sigmaPresetId)
%   2) Methods share the same streams when caseId/sigmaPresetId match
%   3) Backward-compatible: optional legacy noise/noise*.mat + sigma*.mat
%
%   options.persistNoiseLibrary (default false): if false, never read/write
%       noise/library/noise_case_*.mat — noise is regenerated each call (fast,
%       no disk). Set true (or use buildNoiseLibrary) to cache cases on disk.
%   Batch script active.m maps modes: generate | legacy | library via
%   noiseOptsFromMode + buildNoiseCfg before calling loadNoiseCase.

if nargin < 5 || isempty(options)
    options = struct();
end
if ~isfield(options, 'seedBase'), options.seedBase = 20260504; end
if ~isfield(options, 'forceRegenerate'), options.forceRegenerate = false; end
if ~isfield(options, 'saveIfMissing'), options.saveIfMissing = false; end
if ~isfield(options, 'libraryDir'), options.libraryDir = fullfile('noise', 'library'); end
if ~isfield(options, 'preferGeneratedGaussian'), options.preferGeneratedGaussian = true; end
if ~isfield(options, 'persistNoiseLibrary'), options.persistNoiseLibrary = false; end

casePath = fullfile(options.libraryDir, sprintf('noise_case_%d.mat', caseId));

if options.persistNoiseLibrary
    if ~exist(options.libraryDir, 'dir')
        mkdir(options.libraryDir);
    end
    if exist(casePath, 'file') == 2 && ~options.forceRegenerate
        S = load(casePath, 'sigma_head', 'sigma_odem', 'sigma_r', 'noise_odem', 'noise_feat', 'meta');
        [sigma_head, sigma_odem, sigma_r, noise_odem, noise_feat, meta] = unpackAndSlice(S, N, M, caseId, sigmaPresetId);
        return;
    end
end

% Try legacy files first only when explicitly allowed.
legacyNoisePath = fullfile('noise', ['noise' num2str(caseId) '.mat']);
legacySigmaPath = fullfile('noise', ['sigma' num2str(sigmaPresetId) '.mat']);
if ~options.preferGeneratedGaussian && exist(legacyNoisePath, 'file') == 2 && exist(legacySigmaPath, 'file') == 2 && ~options.forceRegenerate
    S1 = load(legacyNoisePath, 'noise_odem', 'noise_feat');
    S2 = load(legacySigmaPath, 'sigma_head', 'sigma_odem', 'sigma_r');
    sigma_head = S2.sigma_head;
    sigma_odem = S2.sigma_odem;
    sigma_r = S2.sigma_r;
    noise_odem = S1.noise_odem(:, 1:N);
    noise_feat = S1.noise_feat(1:M, 1:N);
    meta = struct('source', 'legacy', 'caseId', caseId, 'sigmaPresetId', sigmaPresetId, ...
                  'seed', NaN, 'Nmax', size(S1.noise_odem, 2), 'Mmax', size(S1.noise_feat, 1));
    if options.persistNoiseLibrary && options.saveIfMissing
        if ~exist(options.libraryDir, 'dir')
            mkdir(options.libraryDir);
        end
        save(casePath, 'sigma_head', 'sigma_odem', 'sigma_r', 'noise_odem', 'noise_feat', 'meta');
    end
    return;
end

% Deterministic generation (normrnd: N(0,sigma); requires Statistics Toolbox).
[sigma_head, sigma_odem, sigma_r] = resolveSigma(sigmaPresetId);
seed = options.seedBase + 100000 * sigmaPresetId + caseId;
rng(seed, 'twister');

noise_odem = [normrnd(0, sigma_head, 3, N); normrnd(0, sigma_odem, 3, N)];
rawFeat = normrnd(0, sigma_r, 3, M, N); % 3 x M x N, pages are time steps
noise_feat = squeeze(num2cell(rawFeat, [1]));

meta = struct('source', 'generated', 'caseId', caseId, 'sigmaPresetId', sigmaPresetId, ...
              'seed', seed, 'Nmax', N, 'Mmax', M, 'noiseModel', 'Gaussian(0,sigma)', ...
              'persistNoiseLibrary', options.persistNoiseLibrary);

if options.persistNoiseLibrary && options.saveIfMissing
    if ~exist(options.libraryDir, 'dir')
        mkdir(options.libraryDir);
    end
    save(casePath, 'sigma_head', 'sigma_odem', 'sigma_r', 'noise_odem', 'noise_feat', 'meta');
end
end

function [sigma_head, sigma_odem, sigma_r] = resolveSigma(sigmaPresetId)
sigmaPath = fullfile('noise', ['sigma' num2str(sigmaPresetId) '.mat']);
if exist(sigmaPath, 'file') == 2
    S = load(sigmaPath, 'sigma_head', 'sigma_odem', 'sigma_r');
    sigma_head = S.sigma_head;
    sigma_odem = S.sigma_odem;
    sigma_r = S.sigma_r;
    return;
end

% Default presets compatible with your old scripts.
switch sigmaPresetId
    case 1
        sigma_head = 0.005; sigma_odem = 0.005; sigma_r = 0.005;
    case 2
        sigma_head = 0.01;  sigma_odem = 0.01;  sigma_r = 0.01;
    otherwise
        sigma_head = 0.01;  sigma_odem = 0.01;  sigma_r = 0.01;
end
end

function [sigma_head, sigma_odem, sigma_r, noise_odem, noise_feat, meta] = unpackAndSlice(S, N, M, caseId, sigmaPresetId)
sigma_head = S.sigma_head;
sigma_odem = S.sigma_odem;
sigma_r = S.sigma_r;
noise_odem = S.noise_odem;
noise_feat = S.noise_feat;
if isfield(S, 'meta')
    meta = S.meta;
else
    meta = struct('source', 'library-no-meta', 'caseId', caseId, 'sigmaPresetId', sigmaPresetId, ...
                  'seed', NaN, 'Nmax', size(noise_odem, 2), 'Mmax', size(noise_feat, 1));
end

if size(noise_odem, 2) < N || size(noise_feat, 2) < N || size(noise_feat, 1) < M
    error('Noise case %d exists but is smaller than requested N/M.', caseId);
end
noise_odem = noise_odem(:, 1:N);
noise_feat = noise_feat(1:M, 1:N);
end
