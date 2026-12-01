function reason = frontierTerminationReason(info)
%FRONTIERTERMINATIONREASON Distinguish no frontier from temporary recovery exclusion.
if info.numFrontier>0
    reason='noPath';
elseif isfield(info,'numDeferredFrontier')&&info.numDeferredFrontier>0
    reason='noAvailableGoal'; % do NOT count temporary exclusions as completion
else
    reason='noFrontier';
end
end
