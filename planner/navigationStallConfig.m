function cfg = navigationStallConfig(options)
%NAVIGATIONSTALLCONFIG Shared outer navigation-recovery settings (42code only).
% Override with fields on noiseOptsOverride, e.g.:
%   opts.stallMaxSteps = 5;
%   opts.stallProgressThreshold = 0.1; % metres, cumulative new best distance
%   opts.stallEnabled = false;        % disable outer recovery for comparison
cfg.stallEnabled = true;
cfg.stallMaxSteps = 15;            % navigation steps, NOT the run's 1000-step cap
cfg.stallProgressThreshold = 0.1; % trial starting value; adjust here or in opts
cfg.stallCooldownSteps = 20;     % temporarily exclude an abandoned goal voxel
cfg.stallVerbose = false;        % keep MAT diagnostics, silence per-replan output
if nargin<1 || isempty(options), options=struct(); end
assert(isstruct(options)&&isscalar(options),'navigationStallConfig:options','Options must be a scalar struct.');
for name=fieldnames(cfg)'
    if isfield(options,name{1}), cfg.(name{1})=options.(name{1}); end
end
assert(isscalar(cfg.stallMaxSteps)&&isfinite(cfg.stallMaxSteps)&&cfg.stallMaxSteps>=1 ...
    &&cfg.stallMaxSteps==fix(cfg.stallMaxSteps),'navigationStallConfig:maxSteps','stallMaxSteps must be a positive integer.');
assert(isscalar(cfg.stallProgressThreshold)&&isfinite(cfg.stallProgressThreshold)&&cfg.stallProgressThreshold>0, ...
    'navigationStallConfig:threshold','stallProgressThreshold must be positive (metres).');
assert(isscalar(cfg.stallCooldownSteps)&&isfinite(cfg.stallCooldownSteps)&&cfg.stallCooldownSteps>=1 ...
    &&cfg.stallCooldownSteps==fix(cfg.stallCooldownSteps),'navigationStallConfig:cooldown','Cooldown must be a positive integer.');
assert(isscalar(cfg.stallEnabled)&&ismember(cfg.stallEnabled,[false true]) ...
    &&isscalar(cfg.stallVerbose)&&ismember(cfg.stallVerbose,[false true]), ...
    'navigationStallConfig:flags','Enabled/verbose must be logical scalars.');
end
