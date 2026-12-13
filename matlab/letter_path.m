function [t, p, v, pen, stroke] = letter_path(strokes, place, opt)
% LETTER_PATH  Pen-tip path on the paper for a whole letter: place the learned
% strokes on the paper (similarity transform) and join them with pen-up transits.
%
%   [t, p, v, pen, stroke] = letter_path(strokes, place, opt)
%
%   strokes : 1xS cell, one per stroke in writing order, each a struct from
%             dmp_rollout:  y, yd (N x 2, letter units) and kInk
%   place   : similarity transform letter frame -> paper frame
%               s      scale [m per letter unit]
%               theta  rotation [rad] (0 = letter upright along the paper's x axis)
%               ref    1x2 point of the letter [letter units] (e.g. its centre) ...
%               at     1x2 ... placed at this paper point [m]
%             paper point = s * R(theta) * (y - ref) + at
%   opt     : h_lift  pen-up height [m];  T_z  time to lower or lift [s];
%             T_hover hover time at the start and the end [s];
%             v_move  peak speed of a pen-up move [m/s];  dt  sample time [s]
%   t       : N x 1 time [s];  p, v : N x 3 pen tip position [m] and velocity
%             [m/s] in the PAPER frame {P} (z = height above the paper)
%   pen     : 1 while drawing, 0 in the air;  stroke : stroke number while drawing, else 0
%
%   Sequence: hover above stroke 1 | lower | draw stroke 1 | lift | move above
%   stroke 2 | lower | draw stroke 2 | ... | lift | hover.
%   Lower, lift and move use a quintic time scaling (zero velocity and
%   acceleration at both ends), as in A3. While the pen lifts after a stroke,
%   the horizontal motion follows the DMP's own deceleration samples (after
%   kInk), so the velocity does not jump when the stroke ends.

dt = opt.dt;  h = opt.h_lift;
R2 = [cos(place.theta), -sin(place.theta); sin(place.theta), cos(place.theta)];
mapP = @(y) place.s * (y - place.ref) * R2' + place.at;      % letter -> paper [m]
mapV = @(yd) place.s * yd * R2';                               % velocities
nZ = round(opt.T_z / dt);  nH = round(opt.T_hover / dt);

P = zeros(0, 3);  V = zeros(0, 3);  PEN = zeros(0, 1);  STK = zeros(0, 1);
xy = mapP(strokes{1}.y(1,:));
[P, V, PEN, STK] = add(P, V, PEN, STK, repmat([xy h], nH + 1, 1), zeros(nH + 1, 3), 0, 0);   % hover
[Pn, Vn] = quintic([xy h], [xy 0], nZ, dt);
[P, V, PEN, STK] = add(P, V, PEN, STK, Pn, Vn, 0, 0);                                       % lower
S = numel(strokes);
for k = 1:S
    st = strokes{k};  kI = st.kInk;  Nk = size(st.y, 1);
    xyk = mapP(st.y);  vk = mapV(st.yd);
    % draw (pen down): samples 1..kInk of the DMP rollout
    [P, V, PEN, STK] = add(P, V, PEN, STK, [xyk(1:kI,:), zeros(kI,1)], [vk(1:kI,:), zeros(kI,1)], 1, k);
    % lift: z rises (quintic); x, y follow the DMP's deceleration, then hold
    nExt = Nk - kI;  nL = max(nZ, nExt);
    j = (0:nL)';  idx = kI + min(j, nExt);
    u = j / nL;
    [zs, dzs] = s5(u);
    Vxy = vk(idx,:);  Vxy(j > nExt, :) = 0;
    [P, V, PEN, STK] = add(P, V, PEN, STK, [xyk(idx,:), h * zs], [Vxy, h * dzs / (nL * dt)], 0, 0);
    if k < S
        % move above the start of the next stroke, then lower
        xyn = mapP(strokes{k+1}.y(1,:));
        dist = norm(xyn - P(end,1:2));
        nM = max(round(0.5 / dt), round(1.875 * dist / opt.v_move / dt));   % quintic peak speed = 1.875*dist/T
        [Pn, Vn] = quintic(P(end,:), [xyn h], nM, dt);
        [P, V, PEN, STK] = add(P, V, PEN, STK, Pn, Vn, 0, 0);
        [Pn, Vn] = quintic([xyn h], [xyn 0], nZ, dt);
        [P, V, PEN, STK] = add(P, V, PEN, STK, Pn, Vn, 0, 0);
    end
end
[P, V, PEN, STK] = add(P, V, PEN, STK, repmat(P(end,:), nH + 1, 1), zeros(nH + 1, 3), 0, 0);   % hover
t = (0:size(P,1)-1)' * dt;  p = P;  v = V;  pen = PEN;  stroke = STK;
end

function [P, V, PEN, STK] = add(P, V, PEN, STK, Pn, Vn, pen, stk)
% Append a segment. Its first sample repeats the previous segment's last one,
% so it is dropped (except for the very first segment).
if ~isempty(P), Pn = Pn(2:end,:);  Vn = Vn(2:end,:); end
n = size(Pn, 1);
P = [P; Pn];  V = [V; Vn];  PEN = [PEN; pen * ones(n,1)];  STK = [STK; stk * ones(n,1)];
end

function [Pn, Vn] = quintic(pa, pb, n, dt)
% Straight segment pa -> pb in n steps of dt, quintic time scaling.
u = (0:n)' / n;
[s, ds] = s5(u);
Pn = pa + (pb - pa) .* s;
Vn = (pb - pa) .* ds / (n * dt);
end

function [s, ds] = s5(u)
s  = 10*u.^3 - 15*u.^4 + 6*u.^5;                   % 0 -> 1, zero vel./acc. at both ends
ds = 30*u.^2 - 60*u.^3 + 30*u.^4;                  % d s / d u
end
