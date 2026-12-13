%% A5: learn the letters with dynamic movement primitives (DMP), own code
% Topic 8 seminar, task A5. Due 20 Dec 2026.
% Needs (same folder): read_letter_csv.m, dmp_fit.m, dmp_rollout.m, shape_error.m,
%   letter_path.m (new in A5) and, for the end-to-end check, xarm6_model.m,
%   my_fkine.m, my_jacob.m, clik_dls.m, ikine_lm.m, plot_run.m, save_fig.m,
%   start_log.m; ../splits.json and ../strokes/*.csv (Muhammed, M2 + M4);
%   ../config/T_0P_nominal.csv and ../config/q_write_home.csv (A9).
%   The Robotics Toolbox is NOT needed (the start pose uses our ikine_lm).
% Run from the repo's matlab folder:   A5_dmp_learning
%
% What it does (project plan, task A5 and the evaluation plan):
%   Part 1  checks of the DMP code itself
%   Part 2  number of basis functions K chosen on the VALIDATION split (learning curve)
%   Part 3  learning curve against the number of training demonstrations
%   Part 4  shape error on the TEST split (held out until now) + generation time
%   Part 5  F3: the textbook DMP form (forcing term times (g - y0)) fails
%   Part 6  G3: speed change through tau (0.5x, 1x, 2x)
%   Part 7  G1/G2: placement on the paper (3 positions x 3 scales) and pen-up
%           transits (multi-stroke test on the synthetic A_001)
%   Part 8  end-to-end: learned letter -> pen path -> damped least squares IK (A3)
%           with the joint speed and acceleration check (tau is increased if a
%           joint is too fast: speed limit 1 rad/s, acceleration limit 10 rad/s^2)
% Letters: UCI a, c, o (train / validation / test from splits.json). The real
% uppercase letters follow when M3 is recorded; the code already handles strokes.
%
% Writes: ../results/A5_output.txt, A5_models.mat, A5_summary.csv, A5_*.png,
%         A5_o_centre_40mm.mat, A5_A001_centre_40mm.mat

clear; clc; close all;
start_log('A5');                                   % Command Window output -> results/A5_output.txt

here = fileparts(mfilename('fullpath'));
root = fileparts(here);

%% Settings
letters = {'a', 'c', 'o'};
Ks     = [5 10 15 20 25 30 40 50 60 80 100];       % candidate numbers of basis functions
dt     = 1e-3;                                     % [s] rollout step = IK step of A3
H_mm   = 40;                                       % shape errors in mm for a 40 mm letter
                                                   % (1 letter unit = 40 mm, G2 middle scale)
nList  = [1 2 5 10 20 50];  nRep = 5;              % learning curve over training-set size
speeds = [0.5 1 2];                                % G3
Hs     = [20 40 80];                               % G2 letter heights [mm]
popt.h_lift = 0.01;   % [m] pen-up height. PLACEHOLDER until Davud's measured h_lift (D4)
popt.T_z = 0.5;  popt.T_hover = 0.5;  popt.v_move = 0.1;  popt.dt = dt;
paperW = 0.297;  paperH = 0.210;                   % A4 landscape [m]

splits = jsondecode(fileread(fullfile(root, 'splits.json')));
D = struct();
fprintf('Data (splits.json, whole recordings per split):\n');
for i = 1:numel(letters)
    L = letters{i};
    D.(L).train = load_demos(root, splits.(L).train);
    D.(L).val   = load_demos(root, splits.(L).validation);
    D.(L).test  = load_demos(root, splits.(L).test);
    fprintf('  %s: train %d, validation %d, test %d\n', L, numel(D.(L).train), ...
            numel(D.(L).val), numel(D.(L).test));
end
allPass = true;

%% Part 1a: checks of the DMP code that do not depend on the data
fprintf('\n===== Part 1: checks of the DMP code =====\n');
m0 = dmp_fit(D.a.train(1), 10);  m0.w(:) = 0;      % no forcing term: pure attractor
[~, y, ~, kI] = dmp_rollout(m0, [0 0], [1 1], 0.6, dt);
e1 = norm(y(kI,:) - [1 1]);
fprintf('C1 no forcing term: distance to the goal at t = tau = %.2e (expected ~1e-4)\n', e1);
allPass = report(e1 < 1e-3, allPass);

fprintf('C2 one demonstration, K = 100: RMS distance between the DMP and the demo,\n');
fprintf('   compared at the same normalised time (first 20 training demos per letter)\n');
ok = true;
for i = 1:numel(letters)
    L = letters{i};  rms = zeros(20, 1);
    for d = 1:20
        dm = D.(L).train{d};
        m1 = dmp_fit({dm}, 100);
        [t, y] = dmp_rollout(m1, [], [], [], dt);
        u = dm.t / dm.t(end);
        rms(d) = sqrt(mean(sum((interp1(t, y, u * m1.T) - dm.y).^2, 2)));
    end
    fprintf('   %s: median %.4f, max %.4f letter heights\n', L, median(rms), max(rms));
    ok = ok && max(rms) < 0.03;
end
allPass = report(ok, allPass);

%% Part 2: choose K on the validation split
fprintf('\n===== Part 2: number of basis functions K (validation split) =====\n');
fprintf('Shape error = mean distance after arc-length resampling, mean over demos,\n');
fprintf('in mm for a %d mm letter. Rule: smallest K within 1%% of the best validation error.\n', H_mm);
errK = struct();  Kbest = struct();
for i = 1:numel(letters)
    L = letters{i};
    eTr = zeros(size(Ks));  eVa = zeros(size(Ks));
    for j = 1:numel(Ks)
        m = dmp_fit(D.(L).train, Ks(j));
        yI = ink(m, 1, dt);
        eTr(j) = set_error(yI, D.(L).train) * H_mm;
        eVa(j) = set_error(yI, D.(L).val) * H_mm;
    end
    jBest = find(eVa <= 1.01 * min(eVa), 1);
    Kbest.(L) = Ks(jBest);
    errK.(L) = [eTr; eVa];
    fprintf('  %s  K:     %s\n', L, sprintf('%6d', Ks));
    fprintf('     train: %s mm\n', sprintf('%6.2f', eTr));
    fprintf('     valid: %s mm   -> K = %d (%.2f mm; best %.2f mm at K = %d)\n', ...
            sprintf('%6.2f', eVa), Kbest.(L), eVa(jBest), min(eVa), Ks(find(eVa == min(eVa), 1)));
end

%% Part 1b: pooled DMP vs the average demonstration (needs K from Part 2)
fprintf('\nC3 the DMP learned from all training demos vs their average shape at the\n');
fprintf('   same normalised time (the model is linear, so they should nearly agree)\n');
ok = true;
for i = 1:numel(letters)
    L = letters{i};  tr = D.(L).train;
    m = dmp_fit(tr, Kbest.(L));
    [t, y] = dmp_rollout(m, [], [], [], dt);
    u = linspace(0, 1, 100)';  Ybar = zeros(100, 2);
    for d = 1:numel(tr)
        Ybar = Ybar + interp1(tr{d}.t / tr{d}.t(end), tr{d}.y, u) / numel(tr);
    end
    dist = sqrt(sum((interp1(t, y, u * m.T) - Ybar).^2, 2));
    fprintf('   %s: mean %.4f, max %.4f letter heights\n', L, mean(dist), max(dist));
    ok = ok && mean(dist) < 0.03;
end
allPass = report(ok, allPass);

%% Part 3: learning curve against the number of training demonstrations
fprintf('\n===== Part 3: validation error vs number of training demos (K as chosen) =====\n');
fprintf('%d different subsets per size (consecutive blocks of the shuffled training list)\n', nRep);
errN = struct();
for i = 1:numel(letters)
    L = letters{i};  tr = D.(L).train;  nTr = numel(tr);
    ns = [nList(nList < nTr), nTr];
    E = nan(nRep, numel(ns));
    for j = 1:numel(ns)
        reps = nRep;  if ns(j) == nTr, reps = 1; end
        for r = 1:reps
            idx = mod((r - 1) * floor(nTr / nRep) + (0:ns(j) - 1), nTr) + 1;
            m = dmp_fit(tr(idx), Kbest.(L));
            E(r, j) = set_error(ink(m, 1, dt), D.(L).val) * H_mm;
        end
    end
    errN.(L) = struct('n', ns, 'E', E);
    fprintf('  %s  n:    %s\n', L, sprintf('%7d', ns));
    fprintf('     mean: %s mm\n', sprintf('%7.2f', mean(E, 1, 'omitnan')));
    fprintf('     worst:%s mm\n', sprintf('%7.2f', max(E, [], 1)));
end

%% Part 4: final models and the TEST split
fprintf('\n===== Part 4: test split (not used for any choice) =====\n');
models = struct();  summary = {};
for i = 1:numel(letters)
    L = letters{i};
    m = dmp_fit(D.(L).train, Kbest.(L));
    models.(L) = m;
    yI = ink(m, 1, dt);
    [eMean, eMax] = set_error(yI, D.(L).test);
    tic;  for r = 1:20, [~, ~] = dmp_rollout(m, [], [], [], dt); end
    tGen = toc / 20 * 1000;
    fprintf('  %s: K = %d, %d training demos, duration %.3f s\n', L, m.K, m.nDemos, m.T);
    fprintf('     test shape error: mean %.2f mm, worst %.2f mm (for a %d mm letter)\n', ...
            eMean * H_mm, eMax * H_mm, H_mm);
    fprintf('     time to generate the letter: %.2f ms\n', tGen);
    summary(end+1, :) = {L, m.K, numel(D.(L).train), numel(D.(L).val), numel(D.(L).test), ...
        m.T, errK.(L)(2, Ks == m.K), eMean * H_mm, eMax * H_mm, NaN, NaN, tGen}; %#ok<SAGROW>
end
fprintf('  (The error includes the writer''s own variation: every test demo differs\n');
fprintf('   from the average letter. A6 compares the same numbers with direct replay.)\n');
save(fullfile(root, 'results', 'A5_models.mat'), 'models', 'Kbest', 'errK', 'errN');

%% Part 5: F3, the textbook form f * (g - y0)
fprintf('\n===== Part 5: F3, textbook DMP form (forcing term times (g - y0)) =====\n');
ok = true;
for i = 1:numel(letters)
    L = letters{i};
    mt = dmp_fit(D.(L).train, Kbest.(L), true);
    yT = ink(mt, 1, dt);
    eT = set_error(yT, D.(L).test) * H_mm;
    summary{i, 10} = eT;
    fprintf('  %s: test error textbook %.2f mm vs ours %.2f mm (x %.1f), start-to-goal x %+.2f, y %+.2f\n', ...
            L, eT, summary{i, 8}, eT / summary{i, 8}, mt.g(1) - mt.y0(1), mt.g(2) - mt.y0(2));
    ok = ok && eT > summary{i, 8};                 % textbook worse for every letter
end
% Single demonstration of the o with the smallest horizontal start-to-goal distance,
% asked to end where an average o ends: the textbook form multiplies its x shape
% by the ratio of the two distances.
tr = D.o.train;  dx = cellfun(@(s) s.y(end,1) - s.y(1,1), tr);
[~, dSel] = min(abs(dx));  dm = tr{dSel};
gNew = dm.y(1,:) + (models.o.g - models.o.y0);
mtS = dmp_fit({dm}, Kbest.o, true);  moS = dmp_fit({dm}, Kbest.o);
yTS = ink(mtS, 1, dt, dm.y(1,:), gNew);  yOS = ink(moS, 1, dt, dm.y(1,:), gNew);
fprintf('  one o (%s), x start-to-goal %.4f, asked to end at the average goal (x %.4f):\n', ...
        splits.o.train{dSel}, dx(dSel), gNew(1) - dm.y(1,1));
fprintf('     x shape multiplied by %.0f in the textbook form; letter width: demo %.2f,\n', ...
        (gNew(1) - dm.y(1,1)) / dx(dSel), span(dm.y(:,1)));
fprintf('     textbook %.2f, ours %.2f letter heights\n', span(yTS(:,1)), span(yOS(:,1)));
ok = ok && span(yTS(:,1)) > 5 * span(dm.y(:,1)) && span(yOS(:,1)) < 2 * span(dm.y(:,1));
fprintf('  expected failure of the textbook form reproduced:\n');
allPass = report(ok, allPass);

%% Part 6: G3, speed change through tau
fprintf('\n===== Part 6: G3, speed 0.5x / 1x / 2x (tau = T / speed) =====\n');
ok = true;
for i = 1:numel(letters)
    L = letters{i};  m = models.(L);
    y1 = ink(m, 1, dt);
    fprintf('  %s:', L);
    for sp = speeds
        [~, ys, yds, ks] = dmp_rollout(m, [], [], m.T / sp, dt);
        [~, eMx] = shape_error(ys(1:ks,:), y1);
        vPk = max(sqrt(sum(yds(1:ks,:).^2, 2))) * H_mm;
        fprintf('  %.1fx: %.2f s, peak %4.0f mm/s, path differs by %.2f mm |', ...
                sp, (ks - 1) * dt, vPk, eMx * H_mm);
        ok = ok && eMx * H_mm < 0.5;               % less than a pen line width
        if sp == 1, summary{i, 11} = vPk; end
    end
    fprintf('\n');
end
fprintf('  (largest difference from the 1x path, %d mm letter. In continuous time the\n', H_mm);
fprintf('   path is identical; the 1 ms sampling and the Euler step cause the rest.)\n');
allPass = report(ok, allPass);

%% Part 7: placement on the paper (G1, G2) and pen-up transits
fprintf('\n===== Part 7: placement (3 positions x 3 scales) and pen-up transits =====\n');
posNames = {'centre', 'left edge', 'far edge'};
gridP = struct();  ok = true;
for i = 1:numel(letters)
    L = letters{i};
    st = {rollout_struct(models.(L), 1, dt)};
    [ref, wh] = ink_box(st);
    for a = 1:numel(Hs)
        s = Hs(a) / 1000 / wh(2);  w = s * wh(1);  hh = Hs(a) / 1000;
        ats = [paperW/2, paperH/2;                 % centre of the paper
               0.010 + w/2, paperH/2;              % 10 mm from the left edge
               paperW/2, paperH - 0.010 - hh/2];   % 10 mm from the far edge
        for b = 1:3
            pl = struct('s', s, 'theta', 0, 'ref', ref, 'at', ats(b,:));
            [~, p, ~, pen] = letter_path(st, pl, popt);
            q = p(pen == 1, 1:2);
            inside = all(q(:) >= 0) && all(q(:,1) <= paperW) && all(q(:,2) <= paperH);
            ok = ok && inside;
            gridP.(L){a, b} = q;
        end
    end
end
fprintf('  all 27 letters lie inside the A4 sheet:\n');
allPass = report(ok, allPass);

% Multi-stroke pipeline test on the synthetic A_001 (3 strokes, pen lifts)
fprintf('  multi-stroke test on strokes/A_001.csv (synthetic demo, 1 recording):\n');
strA = read_letter_csv(fullfile(root, 'strokes', 'A_001.csv'));
modelsA = cellfun(@(s) dmp_fit({s}, 10), strA, 'UniformOutput', false);
stA = cellfun(@(m) rollout_struct(m, 1, dt), modelsA, 'UniformOutput', false);
[refA, whA] = ink_box(stA);
plA = struct('s', 0.040 / whA(2), 'theta', 0, 'ref', refA, 'at', [paperW/2, paperH/2]);
[tA, pA, vA, penA, stkA] = letter_path(stA, plA, popt);
fdErr = max(max(abs(diff(pA) / dt - vA(1:end-1,:))));
dvMax = max(sqrt(sum(diff(vA).^2, 2)));
okA = numel(strA) == 3 && isequal(unique(stkA(penA == 1))', 1:3) && ...
      all(pA(:,3) >= -1e-12) && all(abs(pA(penA == 1, 3)) < 1e-12) && ...
      all(stkA(penA == 0) == 0) && fdErr < 0.01 && dvMax < 0.05;
fprintf('     %d strokes, %.2f s; finite-difference vs given velocity: max %.1e m/s;\n', ...
        numel(strA), tA(end), fdErr);
fprintf('     largest velocity change in one 1 ms step: %.4f m/s (no jumps)\n', dvMax);
allPass = report(okA, allPass);

%% Part 8: end-to-end through the IK of A3 (with the joint speed check)
fprintf('\n===== Part 8: end-to-end, learned letter -> damped least squares IK =====\n');
L_pen = 0.20;                                      % [m] NOMINAL (as A3)
robot = xarm6_model(L_pen);
DH = robot.DH;  Tt = robot.T_tool;
T_0P   = readmatrix(fullfile(root, 'config', 'T_0P_nominal.csv'));
q_home = readmatrix(fullfile(root, 'config', 'q_write_home.csv'));
R_d    = T_0P(1:3,1:3) * [0 1 0; 1 0 0; 0 0 -1];  % pen axis = -z_P (as A3, A9)
copt.K = 50;  copt.w0 = 0.01;  copt.lambda_max = 0.05;   % A3 settings
runs = {'o_centre_40mm', {models.o};  'A001_centre_40mm', modelsA};
for r = 1:size(runs, 1)
    name = runs{r, 1};  ms = runs{r, 2};
    fprintf('\n  --- %s ---\n', name);
    st1 = cellfun(@(m) rollout_struct(m, 1, dt), ms, 'UniformOutput', false);
    [ref, wh] = ink_box(st1);
    pl = struct('s', 0.040 / wh(2), 'theta', 0, 'ref', ref, 'at', [paperW/2, paperH/2]);
    sc = 1;                                        % tau multiplier (1 = demonstrated speed)
    for attempt = 1:5
        st = cellfun(@(m) rollout_struct(m, sc, dt), ms, 'UniformOutput', false);
        [t, pP, vP, pen] = letter_path(st, pl, popt);
        p_d = (T_0P * [pP'; ones(1, numel(t))])';  p_d = p_d(:, 1:3);
        v_d = (T_0P(1:3,1:3) * vP')';
        q0 = ikine_lm(DH, Tt, [R_d, p_d(1,:)'; 0 0 0 1], q_home);
        if isempty(q0), error('%s: ikine_lm failed at the start point.', name); end
        out = clik_dls(DH, Tt, q0, t, p_d, v_d, R_d, copt);
        % Joint speed AND acceleration (at the 100 Hz rate sent to the robot).
        % Slowing down by a factor k divides speeds by k and accelerations by k^2.
        qd100 = out.qd(1:10:end, :);
        maxQd  = max(abs(out.qd(:)));
        maxQdd = max(max(abs(diff(qd100)))) / (10 * dt);
        k = max(maxQd / robot.qd_max, sqrt(maxQdd / robot.qdd_max));
        if k <= 1, break; end
        fprintf('  max |qd| %.3f rad/s, max |qdd| %.2f rad/s^2 (limits %.0f, %.0f): tau x %.2f -> ', ...
                maxQd, maxQdd, robot.qd_max, robot.qdd_max, sc);
        sc = sc * k * 1.1;
        fprintf('x %.2f\n', sc);
    end
    [res, okR] = check_run(name, t, out, p_d, pP, pen, T_0P, R_d, DH, Tt, robot, sc, copt, popt);
    allPass = report(okR, allPass);
    save(fullfile(root, 'results', ['A5_' name '.mat']), 'res');
    figs = plot_run(res, robot);
    save_fig(figs(1), ['A5_' name '_path']);
    save_fig(figs(2), ['A5_' name '_joints']);
end

%% Figures
cols = [0 0.45 0.74; 0.85 0.33 0.10; 0.47 0.67 0.19];
f = figure('Name', 'A5 K', 'Position', [60 60 1200 380]);
for i = 1:numel(letters)
    L = letters{i};  subplot(1, 3, i);
    plot(Ks, errK.(L)(1,:), 'o-', 'Color', cols(1,:));  hold on;
    plot(Ks, errK.(L)(2,:), 's-', 'Color', cols(2,:));
    plot(Kbest.(L), errK.(L)(2, Ks == Kbest.(L)), 'kp', 'MarkerSize', 14, 'MarkerFaceColor', 'y');
    grid on;  xlabel('number of basis functions K');  ylabel('shape error [mm, 40 mm letter]');
    title(sprintf('%s: chosen K = %d', L, Kbest.(L)));
    legend('training', 'validation', 'chosen', 'Location', 'northeast');
end
save_fig(f, 'A5_K_curve');

f = figure('Name', 'A5 n', 'Position', [60 60 1200 380]);
for i = 1:numel(letters)
    L = letters{i};  subplot(1, 3, i);  e = errN.(L);
    lo = min(e.E, [], 1);  hi = max(e.E, [], 1);  mu = mean(e.E, 1, 'omitnan');
    semilogx(e.n, mu, 'o-', 'Color', cols(2,:));  hold on;
    for j = 1:numel(e.n), semilogx([e.n(j) e.n(j)], [lo(j) hi(j)], '-', 'Color', cols(2,:)); end
    grid on;  xlim([0.7 200]);                     % keeps the n = 1 bar off the axis edge
    xlabel('number of training demonstrations');  ylabel('validation error [mm, 40 mm letter]');
    title(sprintf('%s, K = %d\nmean and range of %d subsets', L, Kbest.(L), nRep));
end
save_fig(f, 'A5_n_curve');

f = figure('Name', 'A5 letters', 'Position', [60 60 1200 420]);
for i = 1:numel(letters)
    L = letters{i};  subplot(1, 3, i);  te = D.(L).test;
    for d = 1:numel(te), plot(te{d}.y(:,1), te{d}.y(:,2), '-', 'Color', [0.75 0.75 0.75]);  hold on; end
    yI = ink(models.(L), 1, dt);
    plot(yI(:,1), yI(:,2), '-', 'Color', cols(1,:), 'LineWidth', 2.5);
    plot(yI(1,1), yI(1,2), 'o', 'Color', [0 0.5 0], 'MarkerFaceColor', [0 0.5 0]);
    axis equal;  grid on;  xlabel('x [letter heights]');  ylabel('y [letter heights]');
    title(sprintf('%s: DMP (blue) vs %d test demos (grey)\nmean error %.2f mm', L, numel(te), summary{i, 8}));
end
save_fig(f, 'A5_learned_letters');

f = figure('Name', 'A5 F3', 'Position', [60 60 1400 400]);
for i = 1:numel(letters)
    L = letters{i};  subplot(1, 4, i);
    yI = ink(models.(L), 1, dt);  yT = ink(dmp_fit(D.(L).train, Kbest.(L), true), 1, dt);
    plot(yI(:,1), yI(:,2), '-', 'Color', cols(1,:), 'LineWidth', 2);  hold on;
    plot(yT(:,1), yT(:,2), '-', 'Color', cols(2,:), 'LineWidth', 2);
    axis equal;  grid on;  xlabel('x');  ylabel('y');
    title(sprintf('%s, all training demos\nours %.1f mm, textbook %.1f mm', L, summary{i, 8}, summary{i, 10}));
    legend('ours', 'textbook (g - y_0)', 'Location', 'best');
end
subplot(1, 4, 4);
plot(dm.y(:,1), dm.y(:,2), '-', 'Color', [0.6 0.6 0.6], 'LineWidth', 1.5);  hold on;
plot(yOS(:,1), yOS(:,2), '-', 'Color', cols(1,:), 'LineWidth', 2);
plot(yTS(:,1), yTS(:,2), '-', 'Color', cols(2,:), 'LineWidth', 2);
axis equal;  grid on;  xlabel('x');  ylabel('y');
xlim([-1 2]);  ylim([-0.5 1.5]);                   % the textbook path leaves the plot
title(sprintf('one o, new goal\ntextbook: x shape x %.0f, %.0f wide', ...
      (gNew(1) - dm.y(1,1)) / dx(dSel), span(yTS(:,1))));
legend('demo', 'ours', 'textbook', 'Location', 'southwest');
save_fig(f, 'A5_F3_textbook');

f = figure('Name', 'A5 speed', 'Position', [60 60 1200 420]);
for i = 1:numel(letters)
    L = letters{i};  m = models.(L);  subplot(1, 3, i);
    for j = 1:numel(speeds)
        [ts, ys, ~, ks] = dmp_rollout(m, [], [], m.T / speeds(j), dt);
        plot(ts(1:ks), ys(1:ks,1), '-', 'Color', cols(j,:), 'LineWidth', 1.5);  hold on;
        plot(ts(1:ks), ys(1:ks,2), '--', 'Color', cols(j,:), 'LineWidth', 1.5);
    end
    grid on;  xlabel('time [s]');  ylabel('x (solid), y (dashed) [letter heights]');
    title(sprintf('%s: 0.5x (blue), 1x (red), 2x (green)', L));
end
save_fig(f, 'A5_speed');

f = figure('Name', 'A5 grid', 'Position', [60 60 1400 380]);
for i = 1:numel(letters)
    L = letters{i};  subplot(1, 3, i);
    plot([0 paperW paperW 0 0] * 1000, [0 0 paperH paperH 0] * 1000, 'k-');  hold on;
    for a = 1:numel(Hs)
        for b = 1:3
            q = gridP.(L){a, b} * 1000;
            plot(q(:,1), q(:,2), '.', 'Color', cols(a,:), 'MarkerSize', 3);
        end
    end
    axis equal;  xlim([-10 307]);  ylim([-10 220]);
    xlabel('x_P [mm]');  ylabel('y_P [mm]');
    title(sprintf('%s: 20 (blue), 40 (red), 80 mm (green)\ncentre, left edge, far edge', L));
end
save_fig(f, 'A5_grid');

f = figure('Name', 'A5 A001', 'Position', [60 60 1200 420]);
subplot(1, 2, 1);
down = pA;  down(penA == 0, :) = NaN;  up = pA;  up(penA == 1, :) = NaN;
plot(up(:,1) * 1000, up(:,2) * 1000, ':', 'Color', [0.5 0.5 0.5], 'LineWidth', 1);  hold on;
plot(down(:,1) * 1000, down(:,2) * 1000, '-', 'Color', cols(1,:), 'LineWidth', 2);
axis equal;  grid on;  xlabel('x_P [mm]');  ylabel('y_P [mm]');
title('A\_001 (synthetic): pen down (blue), pen up (dotted)');
subplot(1, 2, 2);
plot(tA, pA(:,3) * 1000, '-', 'Color', cols(2,:), 'LineWidth', 1.5);  hold on;
plot(tA, penA * 5, '-', 'Color', cols(1,:));
grid on;  xlabel('time [s]');  ylabel('height z_P [mm] (red), pen state x 5 (blue)');
title('pen height and pen state');
save_fig(f, 'A5_A001_path');

%% Summary table
hdr = {'letter', 'K', 'n_train', 'n_val', 'n_test', 'T_s', 'val_err_mm', 'test_err_mean_mm', ...
       'test_err_max_mm', 'textbook_test_err_mm', 'peak_speed_mm_s', 'gen_time_ms'};
fid = fopen(fullfile(root, 'results', 'A5_summary.csv'), 'w');
fprintf(fid, '%s\n', strjoin(hdr, ','));
for i = 1:size(summary, 1)
    fprintf(fid, '%s,%d,%d,%d,%d,%.4f,%.4f,%.4f,%.4f,%.4f,%.1f,%.3f\n', summary{i, :});
end
fclose(fid);
fprintf('\n  saved results/A5_summary.csv (errors in mm for a %d mm letter)\n', H_mm);

if allPass
    fprintf('\nALL CHECKS PASSED\n');
else
    fprintf('\nSOME CHECKS FAILED\n');
end
diary off

%% local functions
function demos = load_demos(root, ids)
% One single-stroke recording per id (UCI letters have exactly one stroke).
demos = cell(1, numel(ids));
for d = 1:numel(ids)
    s = read_letter_csv(fullfile(root, 'strokes', [ids{d} '.csv']));
    if numel(s) ~= 1, error('%s: expected 1 stroke, found %d', ids{d}, numel(s)); end
    demos{d} = s{1};
end
end

function y = ink(m, sc, dt, y0, g)
% Pen-down part of a rollout (t from 0 to tau); sc multiplies tau.
if nargin < 4, y0 = []; g = []; end
[~, yy, ~, k] = dmp_rollout(m, y0, g, m.T * sc, dt);
y = yy(1:k, :);
end

function st = rollout_struct(m, sc, dt)
[~, st.y, st.yd, st.kInk] = dmp_rollout(m, [], [], m.T * sc, dt);
end

function [ref, wh] = ink_box(st)
% Centre and [width height] of the pen-down part of all strokes (letter units).
Y = [];
for k = 1:numel(st), Y = [Y; st{k}.y(1:st{k}.kInk, :)]; end %#ok<AGROW>
lo = min(Y, [], 1);  hi = max(Y, [], 1);
ref = (lo + hi) / 2;  wh = hi - lo;
end

function [eMean, eMax] = set_error(y, demos)
% Mean over the demos of the mean shape error; largest single point distance.
e = zeros(numel(demos), 2);
for d = 1:numel(demos), [e(d,1), e(d,2)] = shape_error(y, demos{d}.y); end
eMean = mean(e(:,1));  eMax = max(e(:,2));
end

function [res, ok] = check_run(name, t, out, p_d, pP, pen, T_0P, R_d, DH, Tt, robot, sc, copt, popt)
% Forward check of every sample (Lecture 4, eq. 7.5 and 7.6, as in A3) and
% the 100 Hz result struct used by plot_run.
N = numel(t);  p_a = zeros(N, 3);  e_pos = zeros(N, 1);  e_ori = zeros(N, 1);
for k = 1:N
    T = my_fkine(DH, out.q(k,:), 0, Tt);
    p_a(k,:) = T(1:3,4)';
    e_pos(k) = norm(T(1:3,4) - p_d(k,:)');
    Rrel = R_d' * T(1:3,1:3);                      % eq. 7.6 as atan2(sin, cos), see A3
    s_ang = norm([Rrel(3,2) - Rrel(2,3); Rrel(1,3) - Rrel(3,1); Rrel(2,1) - Rrel(1,2)]) / 2;
    e_ori(k) = atan2(s_ang, (trace(Rrel) - 1) / 2);
end
p_a_P = (T_0P \ [p_a'; ones(1, N)])';  p_a_P = p_a_P(:, 1:3);
idx = 1:10:N;                                      % 100 Hz
res.name = name;  res.t = t(idx);  res.q = out.q(idx,:);  res.qd = out.qd(idx,:);
res.pen = pen(idx);  res.p_d = p_d(idx,:);  res.p_a = p_a(idx,:);
res.p_d_P = pP(idx,:);  res.p_a_P = p_a_P(idx,:);
res.e_pos_mm = e_pos(idx) * 1000;  res.e_ori_deg = rad2deg(e_ori(idx));
res.w = out.w(idx);  res.lambda = out.lambda(idx);
res.comp_ms_per_step = out.comp_time / N * 1000;
res.params = struct('dt', t(2) - t(1), 'K', copt.K, 'w0', copt.w0, 'lambda_max', copt.lambda_max, ...
                    'T_0P', T_0P, 'tau_scale', sc, 'h_lift', popt.h_lift);
inLim  = all(all(res.q >= robot.qlim(:,1)' & res.q <= robot.qlim(:,2)'));
margin = min(min(min(res.q - robot.qlim(:,1)', robot.qlim(:,2)' - res.q)));
maxQd  = max(abs(out.qd(:)));
maxDq  = max(max(abs(diff(res.q))));
maxQdd = max(max(abs(diff(res.qd)))) / (res.t(2) - res.t(1));
fprintf('  duration %.2f s (tau x %.2f), %d IK steps, %.3f ms per step\n', t(end), sc, N, res.comp_ms_per_step);
fprintf('  position error  max %.2e mm   mean %.2e mm   (pen down: max %.2e mm)\n', ...
        max(e_pos) * 1000, mean(e_pos) * 1000, max(e_pos(pen == 1)) * 1000);
fprintf('  orientation err max %.2e deg\n', max(rad2deg(e_ori)));
fprintf('  max |qd| %.3f rad/s (limit %.1f) | within joint limits: %d (margin %.2f rad)\n', ...
        maxQd, robot.qd_max, inLim, margin);
fprintf('  max |dq| between 100 Hz samples %.2e rad | manipulability min %.4f | damping max %.3f\n', ...
        maxDq, min(out.w), max(out.lambda));
fprintf('  max |qdd| %.2f rad/s^2 (100 Hz differences; limit %.0f)\n', maxQdd, robot.qdd_max);
ok = max(e_pos) * 1000 < 0.1 && max(rad2deg(e_ori)) < 1e-3 && inLim && maxQd <= robot.qd_max && ...
     maxQdd <= robot.qdd_max && maxDq < 0.01 && all(isfinite(out.q(:)));
end

function r = span(v)
% max - min (MATLAB's range() needs the Statistics Toolbox)
r = max(v) - min(v);
end

function allPass = report(ok, allPass)
if ok, fprintf('  -> PASS\n'); else, fprintf('  -> FAIL\n'); end
allPass = allPass && ok;
end
