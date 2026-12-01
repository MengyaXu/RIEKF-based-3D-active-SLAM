function [replayU, replayEnd] = replayCfg(opts)
%REPLAYCFG Recorded control sequence for a replay run (no planning).
%   opts.replayU   : 6xK executed controls u(:, 1:K) of a source run
%   opts.replayEnd : endReason of the source run, used when the sequence is exhausted
%   The true trajectory depends only on u (the noise enters the odometry and the
%   landmark measurements), so replaying u with the same run index reproduces the
%   source run's true trajectory and measurements exactly; only the estimator differs.
replayU = [];
replayEnd = 'maxSteps';
if isstruct(opts) && isfield(opts, 'replayU') && ~isempty(opts.replayU)
    replayU = opts.replayU;
    if isfield(opts, 'replayEnd') && ~isempty(opts.replayEnd)
        replayEnd = opts.replayEnd;
    end
end
end
