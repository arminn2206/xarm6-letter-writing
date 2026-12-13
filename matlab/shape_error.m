function [eMean, eMax] = shape_error(A, B, n)
% SHAPE_ERROR  Shape distance between two 2-D paths (evaluation plan: "mean and
% max distance ... after arc-length resampling").
%
%   [eMean, eMax] = shape_error(A, B)       A, B : (N x 2) paths, same units
%   [eMean, eMax] = shape_error(A, B, n)    n points (default 100)
%
%   Each path is resampled to n points equally spaced along its own length, so
%   the timing (speed) of the two paths does not matter, only their geometry.
%   Point i of A is compared with point i of B (same fraction of the length):
%   eMean = mean distance, eMax = largest distance, in the units of A and B.

if nargin < 3, n = 100; end
d = sqrt(sum((arclen_resample(A, n) - arclen_resample(B, n)).^2, 2));
eMean = mean(d);  eMax = max(d);
end

function P = arclen_resample(P, n)
seg  = sqrt(sum(diff(P).^2, 2));                   % segment lengths
keep = [true; seg > 0];                            % drop repeated points (interp1 needs
s    = [0; cumsum(seg)];                           % strictly increasing sample points)
s = s(keep);  P = P(keep, :);
P = interp1(s / s(end), P, linspace(0, 1, n)');
end
