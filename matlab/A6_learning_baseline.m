%% A6: learning baseline: direct replay of ONE demonstration vs the learned DMP
% Topic 8 seminar, task A6. Due 22 Dec 2026.
% Needs (same folder): ldlj.m, dtw_mean.m (new in A6) and, from A5,
%   read_letter_csv.m, dmp_rollout.m, shape_error.m, letter_path.m, plus
%   xarm6_model.m, my_fkine.m, my_jacob.m, clik_dls.m, ikine_lm.m, start_log.m,
%   save_fig.m; ../results/A5_models.mat (run A5_dmp_learning first),
%   ../splits.json, ../strokes/*.csv, ../config/T_0P_nominal.csv, ../config/q_write_home.csv.
% Run from the repo's matlab folder:   A6_learning_baseline
%
% Project plan, evaluation plan, "Learning baseline": replay of a single
% resampled demonstration with the same placement and timing, against the
% DMP learned from all training demonstrations. Compare shape error on test
% demonstrations, smoothness, and behaviour at 0.5x and 2x speed.
%
% Which demonstration is replayed: the TRAINING demonstration with the smallest
% mean shape error on the VALIDATION split (the same split that chose K for the
% DMP), so both methods use the validation data once and the test split is
% untouched. This is the strongest single-demonstration baseline we can choose
% fairly. For comparison, the test error of EVERY training demonstration as a
% replay candidate is also reported ("a random demonstration").
% Replay = the demonstration's points joined by a cubic spline and sampled
% every 1 ms (MATLAB spline, which passes through every recorded point).
%
%   Part 1  checks of the new code (replay, LDLJ, DTW)
%   Part 2  choose the replayed demonstration on the validation split
%   Part 3  TEST split: shape error (arc-length and DTW), per-demo comparison
%   Part 4  smoothness (log dimensionless jerk, LDLJ)
%   Part 5  repeatability: 5 disjoint training subsets
%   Part 6  speed 0.5x / 1x / 2x through the IK of A3 (joint speed and acceleration)
%   Part 7  time to generate one letter
%
% Writes: ../results/A6_output.txt, A6_results.mat, A6_summary.csv, A6_*.png

clear; clc; close all;
start_log('A6');                                   % Command Window output -> results/A6_output.txt

here = fileparts(mfilename('fullpath'));
root = fileparts(here);

%% Settings (same as A5)
letters = {'a', 'c', 'o'};
dt     = 1e-3;                                     % [s]
H_mm   = 40;                                       % errors in mm for a 40 mm letter
speeds = [0.5 1 2];
nRep   = 5;                                        % repeatability: disjoint training subsets
popt.h_lift = 0.01;   % [m] PLACEHOLDER until Davud's measured h_lift (as A5)
popt.T_z = 0.5;  popt.T_hover = 0.5;  popt.v_move = 0.1;  popt.dt = dt;
paperW = 0.297;  paperH = 0.210;

f5 = fullfile(root, 'results', 'A5_models.mat');
if ~exist(f5, 'file'), error('Run A5_dmp_learning first (needs results/A5_models.mat).'); end
A5 = load(f5);                                     % fields models, Kbest
splits = jsondecode(fileread(fullfile(root, 'splits.json')));
D = struct();
for i = 1:numel(letters)
    L = letters{i};
    D.(L).train = load_demos(root, splits.(L).train);
    D.(L).val   = load_demos(root, splits.(L).validation);
    D.(L).test  = load_demos(root, splits.(L).test);
end
fprintf('DMP models from A5: K = %d (a), %d (c), %d (o)\n', A5.Kbest.a, A5.Kbest.c, A5.Kbest.o);
allPass = true;

%% Part 1: checks of the new code
fprintf('\n===== Part 1: checks =====\n');
e = 0;
for i = 1:numel(letters)
    L = letters{i};
    for d = 1:20
        dm = D.(L).train{d};
        e = max(e, max(max(abs(spline(dm.t, dm.y', dm.t)' - dm.y))));
        st = replay_struct(dm, 1, dt);
        e = max(e, max(max(abs(st.y([1 end], :) - dm.y([1 end], :)))));
    end
end
fprintf('R1 replay passes through every recorded point and both end points: max error %.1e\n', e);
allPass = report(e < 1e-12, allPass);

ref = -log(204.8);                                 % analytic LDLJ of a minimum-jerk motion
ok = true;
for TA = [1 1; 0.3 5]'                             % [duration; amplitude]
    t = (0:dt:TA(1))';  u = t / TA(1);
    p = [TA(2) * (10*u.^3 - 15*u.^4 + 6*u.^5), zeros(size(t))];
    Lq = ldlj(p, dt);
    fprintf('R2 LDLJ of a minimum-jerk motion (T = %.1f s, size %g): %.3f (analytic %.3f)\n', TA(1), TA(2), Lq, ref);
    ok = ok && abs(Lq - ref) < 0.05;
end
allPass = report(ok, allPass);

P = D.a.train{1}.y;
fprintf('R3 DTW of a path with itself: %.1e (must be 0)\n', dtw_mean(P, P));
allPass = report(dtw_mean(P, P) < 1e-12, allPass);

%% Part 2: choose the replayed demonstration on the validation split
fprintf('\n===== Part 2: replayed demonstration (chosen on the validation split) =====\n');
R = struct();
for i = 1:numel(letters)
    L = letters{i};  tr = D.(L).train;  nTr = numel(tr);
    yR = cell(1, nTr);  eVal = zeros(1, nTr);  eTest = zeros(1, nTr);
    for c = 1:nTr
        yR{c} = replay_y(tr{c}, 1, dt);
        eVal(c)  = set_error(yR{c}, D.(L).val);
        eTest(c) = set_error(yR{c}, D.(L).test); % reported only, never used to choose
    end
    [~, best] = min(eVal);
    R.(L) = struct('best', best, 'id', splits.(L).train{best}, 'eVal', eVal, 'eTest', eTest, 'y', yR{best});
    fprintf('  %s: %s, validation error %.2f mm (median of all %d training demos %.2f mm)\n', ...
            L, R.(L).id, eVal(best) * H_mm, nTr, median(eVal) * H_mm);
end

%% Part 3: TEST split
fprintf('\n===== Part 3: test split, mm for a %d mm letter =====\n', H_mm);
fprintf('Shape error = mean distance after arc-length resampling (as A5); DTW = second view.\n');
res = struct();  okD = true;
for i = 1:numel(letters)
    L = letters{i};  te = D.(L).test;  nTe = numel(te);
    yD = ink(A5.models.(L), 1, dt);  yR = R.(L).y;
    eD = zeros(nTe, 2);  eR = zeros(nTe, 2);  wD = zeros(nTe, 1);  wR = zeros(nTe, 1);
    for d = 1:nTe
        [eD(d,1), eD(d,2)] = shape_error(yD, te{d}.y);
        [eR(d,1), eR(d,2)] = shape_error(yR, te{d}.y);
        wD(d) = dtw_mean(yD, te{d}.y);  wR(d) = dtw_mean(yR, te{d}.y);
    end
    okD = okD && all(wD <= eD(:,1) + 1e-12) && all(wR <= eR(:,1) + 1e-12);
    nWinD = sum(eD(:,1) < eR(:,1));  nWinR = sum(eR(:,1) < eD(:,1));
    pSign = sign_test(nWinD, nWinR);
    pct = 100 * mean(R.(L).eTest > mean(eD(:,1)));
    res.(L) = struct('eD', eD, 'eR', eR, 'wD', wD, 'wR', wR, 'nWinD', nWinD, 'nWinR', nWinR, 'p', pSign);
    fprintf('  %s (%d test demos)\n', L, nTe);
    fprintf('     DMP:    shape mean %5.2f, worst %5.2f | DTW %5.2f\n', mean(eD(:,1)) * H_mm, max(eD(:,2)) * H_mm, mean(wD) * H_mm);
    fprintf('     replay: shape mean %5.2f, worst %5.2f | DTW %5.2f\n', mean(eR(:,1)) * H_mm, max(eR(:,2)) * H_mm, mean(wR) * H_mm);
    fprintf('     per test demo: DMP closer in %d, replay closer in %d (two-sided sign test p = %.2f)\n', nWinD, nWinR, pSign);
    fprintf('     any single training demo as replay: median %.2f, best %.2f; the DMP beats %.0f%% of them\n', ...
            median(R.(L).eTest) * H_mm, min(R.(L).eTest) * H_mm, pct);
end
fprintf('R3b DTW is never larger than the arc-length shape error (as it must be):\n');
allPass = report(okD, allPass);

%% Part 4: smoothness
fprintf('\n===== Part 4: smoothness, log dimensionless jerk (higher = smoother) =====\n');
for i = 1:numel(letters)
    L = letters{i};
    lD = ldlj(ink(A5.models.(L), 1, dt), dt);
    lR = ldlj(R.(L).y, dt);
    lT = cellfun(@(s) ldlj(replay_y(s, 1, dt), dt), D.(L).test);
    res.(L).ldlj = struct('D', lD, 'R', lR, 'test', lT);
    fprintf('  %s: DMP %.2f | replay %.2f | test demos median %.2f (range %.2f to %.2f)\n', ...
            L, lD, lR, median(lT), min(lT), max(lT));
end

%% Part 5: repeatability over 5 disjoint training subsets
fprintf('\n===== Part 5: repeatability, %d disjoint training subsets =====\n', nRep);
fprintf('Each subset: a DMP fitted on it, and its own replay demo chosen on validation.\n');
fprintf('Spread = mean shape error between the %d letters, over all pairs (mm, %d mm letter).\n', nRep, H_mm);
rep = struct();
for i = 1:numel(letters)
    L = letters{i};  tr = D.(L).train;  b = floor(numel(tr) / nRep);
    oD = cell(1, nRep);  oR = cell(1, nRep);
    for r = 1:nRep
        sub = tr((r-1)*b + (1:b));
        oD{r} = ink(dmp_fit(sub, A5.Kbest.(L)), 1, dt);
        ys = cellfun(@(s) replay_y(s, 1, dt), sub, 'UniformOutput', false);
        ev = cellfun(@(y) set_error(y, D.(L).val), ys);
        [~, k] = min(ev);  oR{r} = ys{k};
    end
    rep.(L) = struct('D', {oD}, 'R', {oR}, 'sD', spread(oD) * H_mm, 'sR', spread(oR) * H_mm);
    fprintf('  %s: %d demos per subset | DMP %.2f mm | replay %.2f mm\n', L, b, rep.(L).sD, rep.(L).sR);
end

%% Part 6: speed through the IK of A3
fprintf('\n===== Part 6: speed 0.5x / 1x / 2x through damped least squares IK =====\n');
fprintf('Letter 40 mm high at the paper centre, NO slow-down. k = factor by which\n');
fprintf('the letter would have to be slowed down to respect 1 rad/s and 10 rad/s^2\n');
fprintf('(k <= 1: feasible as it is).\n');
robot = xarm6_model(0.20);                         % L_pen NOMINAL (as A3, A5)
DH = robot.DH;  Tt = robot.T_tool;
T_0P   = readmatrix(fullfile(root, 'config', 'T_0P_nominal.csv'));
q_home = readmatrix(fullfile(root, 'config', 'q_write_home.csv'));
R_d    = T_0P(1:3,1:3) * [0 1 0; 1 0 0; 0 0 -1];
copt.K = 50;  copt.w0 = 0.01;  copt.lambda_max = 0.05;
kNeed = struct();
for i = 1:numel(letters)
    L = letters{i};  m = A5.models.(L);  dm = D.(L).train{R.(L).best};
    kNeed.(L) = zeros(2, numel(speeds));
    for meth = 1:2
        for s = 1:numel(speeds)
            if meth == 1
                st = rollout_struct(m, 1 / speeds(s), dt);   name = 'DMP   ';
            else
                st = replay_struct(dm, speeds(s), dt);       name = 'replay';
            end
            [ref0, wh] = ink_box({st});
            pl = struct('s', 0.040 / wh(2), 'theta', 0, 'ref', ref0, 'at', [paperW/2, paperH/2]);
            [t, pP, vP, pen] = letter_path({st}, pl, popt);
            p_d = (T_0P * [pP'; ones(1, numel(t))])';  p_d = p_d(:, 1:3);
            v_d = (T_0P(1:3,1:3) * vP')';
            q0 = ikine_lm(DH, Tt, [R_d, p_d(1,:)'; 0 0 0 1], q_home);
            out = clik_dls(DH, Tt, q0, t, p_d, v_d, R_d, copt);
            qd100 = out.qd(1:10:end, :);
            maxQd = max(abs(out.qd(:)));
            maxQdd = max(max(abs(diff(qd100)))) / (10 * dt);
            k = max(maxQd / robot.qd_max, sqrt(maxQdd / robot.qdd_max));
            kNeed.(L)(meth, s) = k;
            ePen = 0;
            for j = find(pen == 1)'
                T = my_fkine(DH, out.q(j,:), 0, Tt);  ePen = max(ePen, norm(T(1:3,4) - p_d(j,:)'));
            end
            vS = sqrt(sum(vP(pen == 1, 1:2).^2, 2)) * 1000;
            verdict = 'feasible';  if k > 1, verdict = 'too fast'; end
            fprintf('  %s %s %.1fx: max |qd| %5.2f rad/s, max |qdd| %6.1f rad/s^2 -> k = %5.3f %-8s | pen speed at pen-down %3.0f, before lift %3.0f mm/s | pen-down IK error %.3f mm\n', ...
                    L, name, speeds(s), maxQd, maxQdd, k, verdict, vS(1), vS(end), ePen * 1000);
        end
    end
end
fprintf('  (The replayed demonstrations start and end while the pen moves; the DMP\n');
fprintf('   starts at rest and slows down while the pen lifts, see A5.)\n');

%% Part 7: time to generate one letter
fprintf('\n===== Part 7: time to generate one letter (1 ms samples) =====\n');
for i = 1:numel(letters)
    L = letters{i};  dm = D.(L).train{R.(L).best};
    tic;  for r = 1:20, [~, ~] = dmp_rollout(A5.models.(L), [], [], [], dt); end
    tD = toc / 20 * 1000;
    tic;  for r = 1:20, replay_struct(dm, 1, dt); end
    tR = toc / 20 * 1000;
    res.(L).tGen = [tD tR];
    fprintf('  %s: DMP %.2f ms, replay %.2f ms\n', L, tD, tR);
end

%% Save
save(fullfile(root, 'results', 'A6_results.mat'), 'R', 'res', 'rep', 'kNeed', 'speeds');
fid = fopen(fullfile(root, 'results', 'A6_summary.csv'), 'w');
fprintf(fid, 'letter,method,demo,test_err_mean_mm,test_err_max_mm,test_dtw_mm,closer_in_n_test_demos,sign_test_p,ldlj,repeat_spread_mm,k_0.5x,k_1x,k_2x,gen_time_ms\n');
for i = 1:numel(letters)
    L = letters{i};  r = res.(L);
    fprintf(fid, '%s,DMP,all_training,%.4f,%.4f,%.4f,%d,%.4f,%.3f,%.4f,%.3f,%.3f,%.3f,%.3f\n', L, ...
            mean(r.eD(:,1)) * H_mm, max(r.eD(:,2)) * H_mm, mean(r.wD) * H_mm, r.nWinD, r.p, r.ldlj.D, ...
            rep.(L).sD, kNeed.(L)(1,:), r.tGen(1));
    fprintf(fid, '%s,replay,%s,%.4f,%.4f,%.4f,%d,%.4f,%.3f,%.4f,%.3f,%.3f,%.3f,%.3f\n', L, R.(L).id, ...
            mean(r.eR(:,1)) * H_mm, max(r.eR(:,2)) * H_mm, mean(r.wR) * H_mm, r.nWinR, r.p, r.ldlj.R, ...
            rep.(L).sR, kNeed.(L)(2,:), r.tGen(2));
end
fclose(fid);
fprintf('\n  saved results/A6_results.mat and results/A6_summary.csv\n');

%% Figures
cD = [0 0.45 0.74];  cR = [0.85 0.33 0.10];  cG = [0.6 0.6 0.6];
f = figure('Name', 'A6 shape', 'Position', [60 60 1200 420]);
for i = 1:numel(letters)
    L = letters{i};  r = res.(L);  subplot(1, 3, i);
    jit = @(n) 0.15 * (rand(n, 1) - 0.5);
    rng(1);                                        % same jitter every run
    plot(1 + jit(numel(r.eD(:,1))), r.eD(:,1) * H_mm, 'o', 'Color', cD);  hold on;
    plot(2 + jit(numel(r.eR(:,1))), r.eR(:,1) * H_mm, 'o', 'Color', cR);
    plot(3 + jit(numel(R.(L).eTest)), R.(L).eTest * H_mm, '.', 'Color', cG);
    plot([0.7 1.3], [1 1] * mean(r.eD(:,1)) * H_mm, '-', 'Color', cD, 'LineWidth', 3);
    plot([1.7 2.3], [1 1] * mean(r.eR(:,1)) * H_mm, '-', 'Color', cR, 'LineWidth', 3);
    plot([2.7 3.3], [1 1] * median(R.(L).eTest) * H_mm, '-', 'Color', 'k', 'LineWidth', 3);
    set(gca, 'XTick', 1:3, 'XTickLabel', {'DMP', 'replay', 'any demo'});
    xlim([0.5 3.5]);  grid on;  ylabel('test shape error [mm, 40 mm letter]');
    title(sprintf('%s: each dot = one test demo\n(any demo: one dot per training demo)', L));
end
save_fig(f, 'A6_shape_test');

f = figure('Name', 'A6 letters', 'Position', [60 60 1200 420]);
for i = 1:numel(letters)
    L = letters{i};  subplot(1, 3, i);  te = D.(L).test;
    for d = 1:numel(te), plot(te{d}.y(:,1), te{d}.y(:,2), '-', 'Color', [0.8 0.8 0.8]);  hold on; end
    yD = ink(A5.models.(L), 1, dt);
    h1 = plot(yD(:,1), yD(:,2), '-', 'Color', cD, 'LineWidth', 2.5);
    h2 = plot(R.(L).y(:,1), R.(L).y(:,2), '-', 'Color', cR, 'LineWidth', 2.5);
    axis equal;  grid on;  xlabel('x [letter heights]');  ylabel('y [letter heights]');
    legend([h1 h2], {'DMP', strrep(R.(L).id, '_', '\_')}, 'Location', 'best');
    title(sprintf('%s: DMP vs replay, test demos grey\nmean error %.2f vs %.2f mm', L, ...
          mean(res.(L).eD(:,1)) * H_mm, mean(res.(L).eR(:,1)) * H_mm));
end
save_fig(f, 'A6_letters');

f = figure('Name', 'A6 smoothness', 'Position', [60 60 900 420]);
for i = 1:numel(letters)
    L = letters{i};  l = res.(L).ldlj;
    plot(i + 0.15 * (rand(numel(l.test), 1) - 0.5), l.test, '.', 'Color', cG, 'MarkerSize', 10);  hold on;
    plot(i - 0.25, l.D, 'o', 'Color', cD, 'MarkerFaceColor', cD, 'MarkerSize', 9);
    plot(i + 0.25, l.R, 's', 'Color', cR, 'MarkerFaceColor', cR, 'MarkerSize', 9);
end
set(gca, 'XTick', 1:3, 'XTickLabel', letters);  xlim([0.5 3.5]);  grid on;
ylabel('LDLJ (higher = smoother)');
legend('test demos', 'DMP', 'replay', 'Location', 'best');
title('Smoothness of the pen-down path');
save_fig(f, 'A6_smoothness');

f = figure('Name', 'A6 repeatability', 'Position', [60 60 1200 700]);
for i = 1:numel(letters)
    L = letters{i};
    subplot(2, 3, i);
    for r = 1:nRep, plot(rep.(L).D{r}(:,1), rep.(L).D{r}(:,2), '-', 'Color', cD);  hold on; end
    axis equal;  grid on;  title(sprintf('%s, DMP: %d subsets, spread %.2f mm', L, nRep, rep.(L).sD));
    subplot(2, 3, 3 + i);
    for r = 1:nRep, plot(rep.(L).R{r}(:,1), rep.(L).R{r}(:,2), '-', 'Color', cR);  hold on; end
    axis equal;  grid on;  title(sprintf('%s, replay: %d subsets, spread %.2f mm', L, nRep, rep.(L).sR));
end
save_fig(f, 'A6_repeatability');

f = figure('Name', 'A6 speed', 'Position', [60 60 1200 380]);
for i = 1:numel(letters)
    L = letters{i};  subplot(1, 3, i);
    semilogy(speeds, kNeed.(L)(1,:), 'o-', 'Color', cD, 'LineWidth', 1.5);  hold on;
    semilogy(speeds, kNeed.(L)(2,:), 's-', 'Color', cR, 'LineWidth', 1.5);
    semilogy([0.4 2.2], [1 1], 'k--');
    grid on;  xlim([0.4 2.2]);  ylim([0.5 6]);
    set(gca, 'XTick', speeds, 'YTick', [0.5 1 2 3 4 5], 'YTickLabel', {'0.5','1','2','3','4','5'});
    xlabel('speed (x demonstrated)');  ylabel('needed slow-down k');
    legend('DMP', 'replay', 'k = 1 (feasible below)', 'Location', 'northwest');
    title(sprintf('%s, 40 mm letter at the paper centre', L));
end
save_fig(f, 'A6_speed');

if allPass
    fprintf('\nALL CHECKS PASSED\n');
else
    fprintf('\nSOME CHECKS FAILED\n');
end
diary off

%% local functions
function demos = load_demos(root, ids)
demos = cell(1, numel(ids));
for d = 1:numel(ids)
    s = read_letter_csv(fullfile(root, 'strokes', [ids{d} '.csv']));
    if numel(s) ~= 1, error('%s: expected 1 stroke, found %d', ids{d}, numel(s)); end
    demos{d} = s{1};
end
end

function st = replay_struct(dm, speed, dt)
% Direct replay of one demonstration at the given speed: cubic spline through
% the recorded points, sampled every dt; the last sample is the last point.
T = dm.t(end);  N = round(T / speed / dt);
st.y  = spline(dm.t, dm.y', linspace(0, T, N + 1))';
[~, st.yd] = gradient(st.y, dt);
st.kInk = N + 1;                                   % all samples are pen down, no extra samples
end

function y = replay_y(dm, speed, dt)
st = replay_struct(dm, speed, dt);  y = st.y;
end

function y = ink(m, sc, dt)
[~, yy, ~, k] = dmp_rollout(m, [], [], m.T * sc, dt);
y = yy(1:k, :);
end

function st = rollout_struct(m, sc, dt)
[~, st.y, st.yd, st.kInk] = dmp_rollout(m, [], [], m.T * sc, dt);
end

function [ref, wh] = ink_box(st)
Y = [];
for k = 1:numel(st), Y = [Y; st{k}.y(1:st{k}.kInk, :)]; end %#ok<AGROW>
lo = min(Y, [], 1);  hi = max(Y, [], 1);
ref = (lo + hi) / 2;  wh = hi - lo;
end

function e = set_error(y, demos)
% mean over the demos of the mean shape error
e = 0;
for d = 1:numel(demos), e = e + shape_error(y, demos{d}.y) / numel(demos); end
end

function s = spread(paths)
% mean shape error over all pairs of paths
n = numel(paths);  s = 0;  c = 0;
for i = 1:n
    for j = i+1:n
        s = s + shape_error(paths{i}, paths{j});  c = c + 1;
    end
end
s = s / c;
end

function p = sign_test(w, l)
% Two-sided exact sign test: probability of a split at least this uneven
% if both methods were equally likely to be closer (ties are left out).
n = w + l;
if n == 0, p = 1; return; end
k = min(w, l);
p = min(1, 2 * sum(arrayfun(@(i) nchoosek(n, i), 0:k)) / 2^n);
end

function allPass = report(ok, allPass)
if ok, fprintf('  -> PASS\n'); else, fprintf('  -> FAIL\n'); end
allPass = allPass && ok;
end
