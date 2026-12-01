function m = explorationMetrics(sensedMask, ref, vis_feat)
%EXPLORATIONMETRICS Ground-truth exploration completeness of one run.
%   sensedMask : planning-grid voxels seen from the TRUE trajectory (updateSensedMask)
%   ref        : output of explorationReference
%   vis_feat   : ids of the features observed during the run
%
%   m.explCov : fraction of reachable free voxels that were seen
%               (independent of localization error; 1 = complete exploration)
%   m.featCov : fraction of observable features that were observed

m.explCov = nnz(sensedMask & ref.reachable) / max(1, ref.nReachable);
obs = false(size(ref.observable));
obs(vis_feat(vis_feat <= numel(obs))) = true;
m.featCov = nnz(obs & ref.observable) / max(1, ref.nObservable);
m.nReachable = ref.nReachable;
m.nObservable = ref.nObservable;
end
