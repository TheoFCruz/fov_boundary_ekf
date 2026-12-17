function clearance = trueClearance(result)
%TRUECLEARANCE Leader's distance inside the true visible set at every sample.
%
%   clearance = metrics.trueClearance(result)
%
% clearance(k) = -signedDistance(true visible polygon at sample k, leader),
% positive when the leader is inside the polygon. The polygon is the
% noiseless ray cast (result.RawCasts{k}.VisibleBoundary), so this is the
% oracle counterpart of the barrier: the true h is clearance - margin.
% Samples whose cast polygon is invalid geometry get NaN.

invalidGeometry = { ...
    'metrics:internal:normalizeBoundary:DegenerateBoundary', ...
    'metrics:internal:normalizeBoundary:DegenerateEdge', ...
    'metrics:internal:normalizeBoundary:SelfIntersectingBoundary'};
clearance = nan(numel(result.RawCasts), 1);
for k = 1:numel(result.RawCasts)
    try
        clearance(k) = -metrics.signedEuclideanDistance( ...
            result.RawCasts{k}.VisibleBoundary, result.LeaderPose(k, 1:2));
    catch exception
        if ~any(strcmp(exception.identifier, invalidGeometry))
            rethrow(exception);
        end
    end
end
end
