function L = ldlj(p, dt)
% LDLJ  Log dimensionless jerk of a sampled path (smoothness; higher = smoother).
%
%   L = ldlj(p, dt)      p : N x d positions sampled every dt seconds
%
%   LDLJ = -ln( (t2 - t1)^3 / v_peak^2 * integral |d^2 v / dt^2|^2 dt )
%   (Balasubramanian et al., J. NeuroEng. Rehabil. 12:112, 2015), with v the
%   velocity, v_peak the peak speed and t1, t2 the start and end of the motion.
%   It does not depend on the size or the duration of the motion, so letters
%   of different size and speed can be compared. Derivatives: MATLAB gradient
%   (central differences); integral: trapezoidal rule.
%   Reference value: a minimum-jerk (quintic) point-to-point motion gives
%   -ln(204.8) = -5.32 (used as a check in A6).

v = grad_rows(p, dt);  a = grad_rows(v, dt);  j = grad_rows(a, dt);
T = (size(p, 1) - 1) * dt;
vPeak = max(sqrt(sum(v.^2, 2)));
L = -log(T^3 / vPeak^2 * trapz(sum(j.^2, 2)) * dt);
end

function d = grad_rows(x, dt)
% d/dt along the rows (works for one or more columns)
if size(x, 2) == 1
    d = gradient(x, dt);
else
    [~, d] = gradient(x, dt);
end
end
