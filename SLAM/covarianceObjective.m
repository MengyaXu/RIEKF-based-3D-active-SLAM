function obj = covarianceObjective(P, scoreMode)
%COVARIANCEOBJECTIVE Scalar objective used to rank posterior covariances.
%   scoreMode:
%     'trace' -> trace(P)
%     'det'   -> log(det(P)) for numerical stability (same ordering as det)

if nargin < 2 || isempty(scoreMode)
    scoreMode = 'trace';
end

Psym = (P + P') / 2;

switch lower(char(scoreMode))
    case 'trace'
        obj = trace(Psym);
    case 'det'
        if isempty(Psym)
            obj = 0;
            return;
        end
        [R, p] = chol(Psym);
        if p == 0
            d = diag(R);
            d = max(d, realmin);
            obj = 2 * sum(log(d));
        else
            eigVals = eig(full(Psym));
            eigVals = max(real(eigVals), realmin);
            obj = sum(log(eigVals));
        end
    otherwise
        error('covarianceObjective:unknownMode', 'Unknown score mode "%s".', scoreMode);
end
end
