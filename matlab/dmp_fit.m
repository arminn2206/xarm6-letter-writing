function model = dmp_fit(demos, K, textbook)
% DMP_FIT  Learn one discrete dynamic movement primitive (DMP) for one stroke
% from one or more demonstrations (both paper axes x and y at once). Own code.
%
%   model = dmp_fit(demos, K)          our form: forcing term WITHOUT (g - y0)
%   model = dmp_fit(demos, K, true)    textbook form WITH (g - y0) (failure test F3 only)
%
%   demos : 1xD cell of structs with fields t (Nx1 [s]) and y (Nx2 [letter units])
%   K     : number of Gaussian basis functions
%   model : struct with weights w (Kx2), centres c and widths h (Kx1), gains,
%           and the mean duration T [s], mean start y0 and mean goal g (1x2)
%           of the demonstrations (used as defaults by dmp_rollout)
%
%   Model (Ijspeert et al. 2013, Neural Computation 25(2)), for each axis:
%     tau*dz = az*(bz*(g - y) - z) + f(x),   tau*dy = z,   tau*dx = -ax*x
%     f(x)   = sum_i psi_i(x)*w_i / sum_i psi_i(x) * x      (ours)
%     f(x)   = ... * x * (g - y0)                           (textbook)
%     psi_i  = exp(-h_i*(x - c_i)^2)
%   Gains from the paper: az = 25, bz = az/4, ax = az/3.
%
%   Fitting: every demonstration is resampled to M = 100 points over its
%   normalised time u = t/T (T = its own duration). Demonstrations of different
%   speed therefore line up at the same phase x(u) = exp(-ax*u). With ' = d/du
%   (numerical derivative, MATLAB gradient) and g = the demo's last point:
%     f_target = y'' - az*(bz*(g - y) - y')
%   Each weight is a locally weighted regression pooled over ALL demonstrations:
%     w_i = sum psi_i * xi * f_target / sum psi_i * xi^2,   xi = x  (or x*(g - y0))

if nargin < 3, textbook = false; end
az = 25;  bz = az/4;  ax = az/3;  M = 100;

c = exp(-ax * linspace(0, 1, K))';                 % centres, equally spaced in time
h = zeros(K, 1);
h(1:K-1) = 1 ./ diff(c).^2;                        % width: neighbours overlap at exp(-1)
h(K) = h(K-1);
u  = linspace(0, 1, M)';  du = 1 / (M - 1);
x  = exp(-ax * u);                                 % phase at the M samples
psi = exp(-h' .* (x - c').^2);                     % M x K basis activations

D = numel(demos);
num = zeros(K, 2);  den = zeros(K, 2);
T = zeros(D, 1);  Y0 = zeros(D, 2);  G = zeros(D, 2);
for d = 1:D
    td = demos{d}.t - demos{d}.t(1);
    T(d) = td(end);
    y = interp1(td / T(d), demos{d}.y, u);         % M x 2, resampled at u
    [~, yp]  = gradient(y,  du);                   % dy/du   (along the rows)
    [~, ypp] = gradient(yp, du);                   % d2y/du2
    y0 = y(1,:);  g = y(end,:);
    f = ypp - az * (bz * (g - y) - yp);            % target forcing term, M x 2
    if textbook
        xi = x .* (g - y0);
    else
        xi = x .* [1 1];
    end
    num = num + psi' * (xi .* f);
    den = den + psi' * (xi .^ 2);
    Y0(d,:) = y0;  G(d,:) = g;
end

model.w = num ./ (den + 1e-10);                    % 1e-10 only guards an exact 0/0
model.c = c;  model.h = h;  model.K = K;
model.az = az;  model.bz = bz;  model.ax = ax;
model.textbook = textbook;
model.T  = mean(T);                                % default duration [s]
model.y0 = mean(Y0, 1);                            % default start (letter units)
model.g  = mean(G, 1);                             % default goal
model.nDemos = D;
end
