function [t, y, yd, kInk] = dmp_rollout(model, y0, g, tau, dt)
% DMP_ROLLOUT  Generate a stroke from a learned DMP (see dmp_fit).
%
%   [t, y, yd, kInk] = dmp_rollout(model, y0, g, tau, dt)
%
%   y0, g : 1x2 start and goal [letter units]; [] = the model's mean ones
%   tau   : time constant = drawing time of the stroke [s]; [] = model.T.
%           Speed change (G3): tau = model.T / speed  (2x faster -> tau/2)
%   dt    : integration step [s] (1e-3 = the IK step of A3)
%   t     : (N x 1) time [s];  y, yd : (N x 2) position and velocity
%   kInk  : index of the sample at t = tau. Samples 1..kInk are the stroke
%           (pen down); after it the pen is lifted.
%
%   Integration: explicit Euler on z and y; the phase is exact,
%   x = exp(-ax*t/tau). The system starts at rest (z = 0).
%   The demonstrations end while the pen is still moving (the writer lifted
%   the pen in motion), so at t = tau the DMP is still moving too. Stopping
%   there would be a velocity jump. The rollout therefore continues past tau,
%   with the pen already lifted, until the speed is below 1% of its peak
%   during the stroke (at most until t = 2*tau). letter_path uses these extra
%   samples while the pen rises, so the motion stays smooth.

if isempty(y0),  y0  = model.y0;  end
if isempty(g),   g   = model.g;   end
if isempty(tau), tau = model.T;   end
y0 = y0(:)';  g = g(:)';                           % row vectors
az = model.az;  bz = model.bz;  ax = model.ax;

kInk = round(tau / dt) + 1;                        % sample at t = tau
Nmax = round(2 * tau / dt) + 1;                    % hard stop at t = 2*tau
t = (0:Nmax-1)' * dt;
y = zeros(Nmax, 2);  yd = zeros(Nmax, 2);
yy = y0;  z = [0 0];  peak = 0;  N = Nmax;
for k = 1:Nmax
    x = exp(-ax * t(k) / tau);
    psi = exp(-model.h .* (x - model.c).^2);       % K x 1
    s = sum(psi);
    if s > 0
        f = (psi' * model.w) / s * x;              % 1 x 2
    else
        f = [0 0];                                 % far beyond the last centre
    end
    if model.textbook, f = f .* (g - y0); end
    zd = (az * (bz * (g - yy) - z) + f) / tau;
    y(k,:) = yy;  yd(k,:) = z / tau;
    sp = norm(yd(k,:));
    if k <= kInk
        peak = max(peak, sp);
    elseif sp < 0.01 * peak
        N = k;  break;                             % at rest: stop here
    end
    yy = yy + yd(k,:) * dt;                        % Euler step
    z  = z + zd * dt;
end
t = t(1:N);  y = y(1:N,:);  yd = yd(1:N,:);
end
