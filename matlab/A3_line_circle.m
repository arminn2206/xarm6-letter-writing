%% A3: closed-loop differential IK (damped least squares): line, circle, singularity
% Topic 8 seminar, task A3. Due 16 Dec 2026.
% Needs (same folder): my_fkine.m, my_jacob.m, xarm6_model.m, clik_dls.m,
%   plot_run.m, write_traj_csv.m; ../config/T_0P_nominal.csv and
%   ../config/q_write_home.csv (from A9); Robotics Toolbox 10.4 (only ikine).
% Run from the repo's matlab folder:   A3_line_circle
%
% Scenarios (evaluation plan):
%   T1_line    100 mm straight line on the paper, pen down
%   T2_circle  circle of radius 40 mm on the paper, pen down
%   F1_reach   line that leaves the reachable area (expected FAILURE:
%              shows that damping keeps the motion bounded, and that the
%              speed check rejects the trajectory)
% Each run: hover 30 mm above the start (0.5 s), lower (1 s), draw, lift (1 s),
% hover (0.5 s). Every segment uses a quintic time scaling, so the pen starts
% and stops with zero velocity and acceleration.
%
% Writes: ../results/A3_output.txt, ../results/A3_<run>.mat, ../results/A3_<run>_path.png,
%         ../results/A3_<run>_joints.png, ../traj/T1_line.csv, ../traj/T2_circle.csv

clear; clc; close all;
start_log('A3');                       % Command Window output -> results/A3_output.txt

here = fileparts(mfilename('fullpath'));
root = fileparts(here);
L_pen = 0.20;                                   % [m] NOMINAL
[robot, xarm] = xarm6_model(L_pen);
DH = robot.DH;  Tt = robot.T_tool;
T_0P   = readmatrix(fullfile(root, 'config', 'T_0P_nominal.csv'));
q_home = readmatrix(fullfile(root, 'config', 'q_write_home.csv'));
R_d    = T_0P(1:3,1:3) * [0 1 0; 1 0 0; 0 0 -1];   % pen axis = -z_P (as in A9)
for f = {'results', 'traj'}
    if ~exist(fullfile(root, f{1}), 'dir'), mkdir(fullfile(root, f{1})); end
end

% Settings (chosen from tests, see the A3 notes)
dt      = 1e-3;          % [s] IK integration step (1 kHz)
every   = 10;            % keep every 10th sample -> 100 Hz output
opts.K          = 50;    % [1/s] feedback gain
opts.w0         = 0.01;  % damping switches on below this manipulability
opts.lambda_max = 0.05;  % maximum damping
h_hover = 0.03;          % [m] pen-up height for these tests

% Paper centre in paper coordinates
xc = 0.297/2;  yc = 0.210/2;

% Run definitions: P(s) = point on the paper for s in [0,1], dP = dP/ds
runs(1).name = 'T1_line';    runs(1).T_draw = 2.0;  runs(1).expectFail = false;
runs(1).P  = @(s) [xc - 0.05 + 0.10*s, yc + 0*s];
runs(1).dP = @(s) [0.10 + 0*s, 0*s];
runs(1).seed = q_home;

r = 0.04;  phi = @(s) -pi/2 + 2*pi*s;           % start at the bottom, counter-clockwise
runs(2).name = 'T2_circle';  runs(2).T_draw = 5.0;  runs(2).expectFail = false;
runs(2).P  = @(s) [xc + r*cos(phi(s)), yc + r*sin(phi(s))];
runs(2).dP = @(s) [-2*pi*r*sin(phi(s)), 2*pi*r*cos(phi(s))];
runs(2).seed = q_home;

runs(3).name = 'F1_reach';   runs(3).T_draw = 2.0;  runs(3).expectFail = true;
runs(3).P  = @(s) [xc + 0*s, 0.315 + 0.10*s];   % x0 from 0.66 m to 0.76 m (limit ~0.72 m)
runs(3).dP = @(s) [0*s, 0.10 + 0*s];
runs(3).seed = [0, 0.94, -2.01, 0, 1.07, 0];    % stretched-arm branch

allPass = true;
for i = 1:numel(runs)
    R = runs(i);
    fprintf('\n===== %s =====\n', R.name);

    % Generate the path; if a joint is too fast, slow the drawing down (max 3 tries)
    for attempt = 1:3
        [t, p_d, v_d, pen, p_d_P] = make_path(R.P, R.dP, R.T_draw, h_hover, T_0P, dt);
        q0 = xarm.ikine([R_d, p_d(1,:)'; 0 0 0 1], 'q0', R.seed);   % numerical IK, start pose
        if isempty(q0), error('%s: ikine failed at the start point.', R.name); end
        out = clik_dls(DH, Tt, q0, t, p_d, v_d, R_d, opts);
        maxQd = max(abs(out.qd(:)));
        if R.expectFail || maxQd <= robot.qd_max, break; end
        fprintf('  max |qd| = %.3f rad/s > %.1f: drawing time %.2f s -> ', maxQd, robot.qd_max, R.T_draw);
        R.T_draw = R.T_draw * maxQd / robot.qd_max * 1.1;
        fprintf('%.2f s\n', R.T_draw);
    end

    % Forward check of every sample (Lecture 4, eq. 7.5 and 7.6)
    N = numel(t);  p_a = zeros(N, 3);  e_pos = zeros(N, 1);  e_ori = zeros(N, 1);
    for k = 1:N
        T = my_fkine(DH, out.q(k,:), 0, Tt);
        p_a(k,:) = T(1:3,4)';
        e_pos(k) = norm(T(1:3,4) - p_d(k,:)');
        % Eq. (7.6) is the angle of the relative rotation R_d' R. acos((tr - 1)/2)
        % cannot resolve angles below ~1e-6 deg in double precision, so the same
        % angle is evaluated as atan2(sin, cos): identical for rotation matrices,
        % accurate near zero. sin = norm of the axis part (Rrel - Rrel')/2.
        Rrel = R_d' * T(1:3,1:3);
        s_ang = norm([Rrel(3,2) - Rrel(2,3); Rrel(1,3) - Rrel(3,1); Rrel(2,1) - Rrel(1,2)]) / 2;
        e_ori(k) = atan2(s_ang, (trace(Rrel) - 1) / 2);
    end
    p_a_P = (T_0P \ [p_a'; ones(1, N)])';  p_a_P = p_a_P(:, 1:3);

    % 100 Hz result (what is saved, plotted and exported)
    idx = 1:every:N;
    res.name = R.name;  res.t = t(idx);  res.q = out.q(idx,:);  res.qd = out.qd(idx,:);
    res.pen = pen(idx);  res.p_d = p_d(idx,:);  res.p_a = p_a(idx,:);
    res.p_d_P = p_d_P(idx,:);  res.p_a_P = p_a_P(idx,:);
    res.e_pos_mm = e_pos(idx)*1000;  res.e_ori_deg = rad2deg(e_ori(idx));
    res.w = out.w(idx);  res.lambda = out.lambda(idx);
    res.comp_ms_per_step = out.comp_time / N * 1000;
    res.params = struct('dt', dt, 'K', opts.K, 'w0', opts.w0, 'lambda_max', opts.lambda_max, ...
                        'L_pen', L_pen, 'T_0P', T_0P, 'T_draw', R.T_draw, 'h_hover', h_hover);

    % Checks
    inLim = all(all(res.q >= robot.qlim(:,1)' & res.q <= robot.qlim(:,2)'));
    margin = min(min(min(res.q - robot.qlim(:,1)', robot.qlim(:,2)' - res.q)));
    maxQd = max(abs(out.qd(:)));
    maxDq = max(max(abs(diff(res.q))));
    fprintf('  drawing time %.2f s, %d IK steps, %.3f ms per step\n', R.T_draw, N, res.comp_ms_per_step);
    fprintf('  position error  max %.2e mm   mean %.2e mm   (pen down: max %.2e mm)\n', ...
            max(e_pos)*1000, mean(e_pos)*1000, max(e_pos(pen == 1))*1000);
    fprintf('  orientation err max %.2e deg  (eq. 7.6, evaluated with atan2)\n', max(rad2deg(e_ori)));
    fprintf('  max |qd| %.3f rad/s (limit %.1f) | within joint limits: %d (margin %.2f rad)\n', ...
            maxQd, robot.qd_max, inLim, margin);
    fprintf('  max |dq| between 100 Hz samples %.2e rad | manipulability min %.4f | damping max %.3f\n', ...
            maxDq, min(out.w), max(out.lambda));

    if ~R.expectFail
        % Why closed loop: same path without feedback (K = 0)
        o0 = opts;  o0.K = 0;
        out0 = clik_dls(DH, Tt, q0, t, p_d, v_d, R_d, o0);
        e0 = 0;
        for k = 1:N
            T = my_fkine(DH, out0.q(k,:), 0, Tt);  e0 = max(e0, norm(T(1:3,4) - p_d(k,:)'));
        end
        fprintf('  (without feedback, K = 0: max position error %.2e mm)\n', e0*1000);

        % accuracy: 0.1 mm (far below a pen line width, ~0.5 mm), 0.001 deg
        ok = max(e_pos)*1000 < 0.1 && max(rad2deg(e_ori)) < 1e-3 && inLim && ...
             maxQd <= robot.qd_max && maxDq < 0.01 && all(isfinite(out.q(:)));
        allPass = report(ok, allPass);
        write_traj_csv(fullfile(root, 'traj', [R.name '.csv']), res.t, res.q, res.qd, res.pen, res.p_d);
    else
        % Same path without damping, for comparison
        o0 = opts;  o0.lambda_max = 0;
        out0 = clik_dls(DH, Tt, q0, t, p_d, v_d, R_d, o0);
        fprintf('  (without damping: max |qd| %.3g rad/s)\n', max(abs(out0.qd(:))));
        % Expected: damping switched on, motion stayed finite, speed check rejects it
        ok = max(out.lambda) > 0 && all(isfinite(out.q(:))) && maxQd > robot.qd_max;
        fprintf('  expected failure reproduced (damping active, bounded, rejected by speed check):\n');
        allPass = report(ok, allPass);
    end

    save(fullfile(root, 'results', ['A3_' R.name '.mat']), 'res');
    figs = plot_run(res, robot);
    save_fig(figs(1), ['A3_' R.name '_path']);
    save_fig(figs(2), ['A3_' R.name '_joints']);
end

if allPass
    fprintf('\nALL CHECKS PASSED\n');
else
    fprintf('\nSOME CHECKS FAILED\n');
end
diary off

%% local functions
function [t, p_d, v_d, pen, p_P] = make_path(P, dP, T_draw, h, T_0P, dt)
% hover (0.5 s) | lower (1 s) | draw (T_draw) | lift (1 s) | hover (0.5 s)
% Positions/velocities first in paper coordinates, then mapped to {0}.
s5  = @(u) 10*u.^3 - 15*u.^4 + 6*u.^5;          % quintic, 0 -> 1
ds5 = @(u) 30*u.^2 - 60*u.^3 + 30*u.^4;         % its derivative d s5 / du
D = [0.5, 1.0, T_draw, 1.0, 0.5];               % segment durations [s]
tb = [0, cumsum(D)];                            % segment boundaries
t = (0:dt:tb(end))';  N = numel(t);
p_P = zeros(N, 3);  v_P = zeros(N, 3);  pen = zeros(N, 1);
P0 = P(0);  P1 = P(1);
for k = 1:N
    seg = find(t(k) < tb(2:end) - 1e-12, 1);    % first segment that has not ended
    if isempty(seg), seg = 5; end               % the very last sample
    u = (t(k) - tb(seg)) / D(seg);
    switch seg
        case 1, p_P(k,:) = [P0, h];
        case 2, p_P(k,:) = [P0, h*(1 - s5(u))];   v_P(k,3) = -h*ds5(u)/D(2);
        case 3, p_P(k,:) = [P(s5(u)), 0];         v_P(k,1:2) = dP(s5(u)) * ds5(u)/D(3);
                pen(k) = 1;
        case 4, p_P(k,:) = [P1, h*s5(u)];         v_P(k,3) =  h*ds5(u)/D(4);
        case 5, p_P(k,:) = [P1, h];
    end
end
p_d = (T_0P * [p_P'; ones(1, N)])';  p_d = p_d(:, 1:3);
v_d = (T_0P(1:3,1:3) * v_P')';
end

function allPass = report(ok, allPass)
if ok, fprintf('  -> PASS\n'); else, fprintf('  -> FAIL\n'); end
allPass = allPass && ok;
end
