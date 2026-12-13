function d = dtw_mean(A, B, n)
% DTW_MEAN  Dynamic time warping distance between two 2-D paths (evaluation
% plan: "DTW distance as a second view" of the shape error). Own code.
%
%   d = dtw_mean(A, B)       A, B : (N x 2) paths, same units
%   d = dtw_mean(A, B, n)    n points per path after resampling (default 100)
%
%   Both paths are first resampled to n points equally spaced along their
%   length (as in shape_error). DTW then pairs the points so that the summed
%   distance is smallest, allowing a point to be matched to several points of
%   the other path (steps (1,1), (1,0), (0,1)). d = that sum / number of pairs
%   = mean distance along the best matching. Because the one-to-one matching
%   of shape_error is one of the allowed matchings, d <= shape_error mean.

if nargin < 3, n = 100; end
a = arclen(A, n);  b = arclen(B, n);
C = sqrt((a(:,1) - b(:,1)').^2 + (a(:,2) - b(:,2)').^2);   % n x n point distances
S = inf(n + 1);  P = zeros(n + 1);  S(1,1) = 0;             % summed cost, pairs used
for i = 2:n+1
    for j = 2:n+1
        [m, k] = min([S(i-1,j-1), S(i-1,j), S(i,j-1)]);     % diagonal first on ties
        S(i,j) = C(i-1,j-1) + m;
        if k == 1
            P(i,j) = P(i-1,j-1) + 1;
        elseif k == 2
            P(i,j) = P(i-1,j) + 1;
        else
            P(i,j) = P(i,j-1) + 1;
        end
    end
end
d = S(n+1,n+1) / P(n+1,n+1);
end

function P = arclen(P, n)
seg  = sqrt(sum(diff(P).^2, 2));
keep = [true; seg > 0];
s = [0; cumsum(seg)];  s = s(keep);  P = P(keep,:);
P = interp1(s / s(end), P, linspace(0, 1, n)');
end
