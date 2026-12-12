%% A4: IK baseline - numerical IK (Levenberg-Marquardt) vs our damped least squares IK
% Topic 8 seminar, task A4. Due 18 Dec 2026.
% Needs (same folder): my_fkine.m, my_jacob.m, xarm6_model.m, ikine_lm.m,
%   start_log.m, save_fig.m; the A3 results ../results/A3_T1_line.mat,
%   A3_T2_circle.mat, A3_F1_reach.mat; Robotics Toolbox 10.4.
% Run: run_all (recommended: A3 is re-run first, so both methods are timed in
%   the same MATLAB session), or A4_ikine_baseline on its own.
%
% Method (project plan "Baselines"; seminar instructions, example study 3.1 item 5):
%   For every 100 Hz sample of the SAME desired pen path that A3 used, solve the
%   full pose IK numerically, seeded with the previous sample's solution. The
%   first sample is seeded with A3's start configuration, so both methods start
%   from the same posture. Two versions of the SAME algorithm are run:
%     ikine      the Robotics Toolbox's ikine, as people use it (accuracy, failures,
%                smoothness and "as used" time are reported for this one)
%     ikine_lm   an exact re-implementation of ikine's algorithm on our own
%                my_fkine / my_jacob: it must give the same answers, and its time
%                is compared with the DLS time on equal footing (same building blocks)
%   Joint limits are NOT considered by ikine. A sample where it does not converge
%   returns []; the previous joint vector is then held (as a controller would hold
%   its last command) and the sample is counted as a failure.
% Compared, with the same definitions for both methods:
%   accuracy     position error, Lecture 4 eq. (7.5); orientation error, eq. (7.6)
%   smoothness   joint velocity and acceleration, central differences of q at 100 Hz
%   continuity   max |dq| between consecutive samples
%   limits       samples outside the joint limits, smallest limit margin
%   failures     samples where ikine did not converge
%   cost         FK + Jacobian evaluations per 100 Hz sample (implementation-independent);
%                DLS: 10 steps of 1 ms, each 1 FK + 1 Jacobian = 20 per sample
%   time         per 100 Hz sample; DLS = A3's measured time per 1 ms step x 10
%
% Writes: ../results/A4_output.txt, A4_summary.csv, A4_<run>.mat, A4_<run>_compare.png

clear; clc; close all;
start_log('A4');                       % Command Window output -> results/A4_output.txt

here = fileparts(mfilename('fullpath'));
root = fileparts(here);
L_pen = 0.20;                                    % [m] NOMINAL, same as A3
[robot, xarm] = xarm6_model(L_pen);
DH = robot.DH;  Tt = robot.T_tool;

% Computer and software, required next to any timing (project plan, Metrics)
cpu = getenv('PROCESSOR_IDENTIFIER');
if ispc
    [st, out] = system('powershell -NoProfile -Command "(Get-CimInstance Win32_Processor).Name"');
    if st == 0 && ~isempty(strtrim(out)), cpu = strtrim(out); end
end
fprintf('CPU: %s\nMATLAB %s\n', cpu, version);

runs = {'T1_line', 'T2_circle', 'F1_reach'};
expectFail = [false, false, true];
summary = {};                                    % rows for A4_summary.csv
allPass = true;

for i = 1:numel(runs)
    name = runs{i};
    f = fullfile(root, 'results', ['A3_' name '.mat']);
    if ~exist(f, 'file'), error('%s not found: run A3_line_circle first.', f); end
    S = load(f);  dls = S.res;                   % A3 result (100 Hz)
    fprintf('\n===== %s =====\n', name);
    fi = dir(f);
    age_h = (now - fi.datenum) * 24;
    if age_h > 1
        fprintf(['  NOTE: the A3 file is %.1f h old, so the DLS time comes from an earlier ' ...
                 'MATLAB session.\n  For same-session timing run run_all.\n'], age_h);
    end

    T_0P = dls.params.T_0P;
    R_d  = T_0P(1:3,1:3) * [0 1 0; 1 0 0; 0 0 -1];   % same pen orientation as A3
    N  = numel(dls.t);
    dt = dls.t(2) - dls.t(1);                    % 0.01 s
    Td = @(k) [R_d, dls.p_d(k,:)'; 0 0 0 1];

    % Warm-up calls (not timed): MATLAB loads and compiles code on first use
    xarm.ikine(Td(1), 'q0', dls.q(1,:), 'quiet');
    ikine_lm(DH, Tt, Td(1), dls.q(1,:));

    % --- toolbox ikine, one sample at a time, seeded with the previous solution
    Q = zeros(N, 6);  fail = false(N, 1);  t_ms = zeros(N, 1);
    q_prev = dls.q(1,:);
    for k = 1:N
        tic;
        q = xarm.ikine(Td(k), 'q0', q_prev, 'quiet');
        t_ms(k) = toc * 1000;
        if isempty(q), fail(k) = true;  q = q_prev;  end   % hold the last joint vector
        Q(k,:) = q;  q_prev = q;
    end

    % --- the same algorithm on our own kinematics functions
    Ql = zeros(N, 6);  fail_l = false(N, 1);  tl_ms = zeros(N, 1);
    iters = zeros(N, 1);  kin = zeros(N, 1);
    q_prev = dls.q(1,:);
    for k = 1:N
        tic;
        [q, iters(k), nfk, njac] = ikine_lm(DH, Tt, Td(k), q_prev);
        tl_ms(k) = toc * 1000;
        kin(k) = nfk + njac;
        if isempty(q), fail_l(k) = true;  q = q_prev;  end
        Ql(k,:) = q;  q_prev = q;
    end
    flag_diff = sum(fail ~= fail_l);
    port_diff = max(max(abs(Ql(~fail & ~fail_l,:) - Q(~fail & ~fail_l,:))));

    % --- the same metrics for both methods
    ik = metrics(Q, dls.p_d, dls.pen, R_d, DH, Tt, robot, dt);
    dm = metrics(dls.q, dls.p_d, dls.pen, R_d, DH, Tt, robot, dt);
    ik.failures = sum(fail);                dm.failures = 0;
    ik.kin_mean = mean(kin);                dm.kin_mean = 20;
    ik.iter_mean = mean(iters);             dm.iter_mean = NaN;
    ik.time_mean_ms = mean(t_ms);           ik.time_max_ms = max(t_ms);
    ik.time_total_s = sum(t_ms) / 1000;
    ik.lm_mean_ms   = mean(tl_ms);          ik.lm_max_ms   = max(tl_ms);
    dm.time_mean_ms = dls.comp_ms_per_step * 10;        % 10 steps of 1 ms per sample
    dm.time_max_ms  = NaN;                              % A3 measured only the total
    dm.time_total_s = dls.comp_ms_per_step * ((N - 1) * 10 + 1) / 1000;
    dm.lm_mean_ms   = NaN;                  dm.lm_max_ms   = NaN;
    agree = max(max(abs(Q - dls.q)));                   % same branch -> tiny difference

    fprintf('  %-34s %12s %12s\n', '', 'ikine', 'DLS (A3)');
    pr('failures [samples]',                ik.failures,     dm.failures,     '%12d');
    pr('max position error [mm]',           ik.max_pos_mm,   dm.max_pos_mm,   '%12.2e');
    pr('mean position error [mm]',          ik.mean_pos_mm,  dm.mean_pos_mm,  '%12.2e');
    pr('  pen down, max [mm]',              ik.max_pos_down, dm.max_pos_down, '%12.2e');
    pr('max orientation err [deg]',         ik.max_ori_deg,  dm.max_ori_deg,  '%12.2e');
    pr('max |qd| [rad/s]',                  ik.max_qd,       dm.max_qd,       '%12.3f');
    pr('max |qdd| [rad/s^2]',               ik.max_qdd,      dm.max_qdd,      '%12.3f');
    pr('max |dq| per sample [rad]',         ik.max_dq,       dm.max_dq,       '%12.2e');
    pr('joint-limit violations',            ik.limit_viol,   dm.limit_viol,   '%12d');
    pr('min joint-limit margin [rad]',      ik.min_margin,   dm.min_margin,   '%12.2f');
    pr('iterations per sample, mean',       ik.iter_mean,    dm.iter_mean,    '%12.2f');
    pr('FK + Jacobian calls per sample',    ik.kin_mean,     dm.kin_mean,     '%12.1f');
    pr('time/sample, toolbox, mean [ms]',   ik.time_mean_ms, NaN,             '%12.3f');
    pr('time/sample, toolbox, max [ms]',    ik.time_max_ms,  NaN,             '%12.3f');
    pr('time/sample, own code, mean [ms]',  ik.lm_mean_ms,   dm.time_mean_ms, '%12.3f');
    pr('time/sample, own code, max [ms]',   ik.lm_max_ms,    dm.time_max_ms,  '%12.3f');
    fprintf('  max |q_ikine - q_DLS| = %.2e rad\n', agree);
    fprintf('  own-code copy vs toolbox ikine: %d differing failure flags, max |dq| %.2e rad\n', ...
            flag_diff, port_diff);

    % Checks of the baseline itself (not "which method wins")
    okPort = flag_diff <= ceil(0.01 * N) && (isempty(port_diff) || port_diff < 1e-8);
    if ~expectFail(i)
        ok = okPort && ik.failures == 0 && ik.max_pos_mm < 1e-3 && ik.limit_viol == 0 && ...
             ik.max_dq < 0.01 && agree < 1e-3;
        fprintf('  converged on every sample, same branch as DLS, own-code copy identical:\n');
    else
        ok = okPort && ik.failures > 0;
        fprintf('  expected failure reproduced (ikine does not converge past the reach limit),\n');
        fprintf('  own-code copy identical:\n');
    end
    allPass = report(ok, allPass);

    % --- save
    base.name = name;  base.t = dls.t;  base.q = Q;  base.fail = fail;  base.time_ms = t_ms;
    base.q_lm = Ql;  base.fail_lm = fail_l;  base.time_lm_ms = tl_ms;
    base.iters = iters;  base.kin_calls = kin;
    base.e_pos_mm = ik.e_pos_mm;  base.e_ori_deg = ik.e_ori_deg;  base.qd_fd = ik.qd;
    base.metrics = ik;  base.dls_metrics = dm;  base.q_agree_rad = agree;
    base.cpu = cpu;  base.matlab = version;
    save(fullfile(root, 'results', ['A4_' name '.mat']), 'base');

    % --- plot (explicit colours and handles for every line)
    red = [0.85 0.10 0.10];  blue = [0.00 0.35 0.80];  green = [0.10 0.60 0.20];
    fig = figure('Name', ['A4 ' name], 'Position', [80 80 1150 720]);
    tl = tiledlayout(2, 2, 'TileSpacing', 'compact');
    title(tl, ['A4 ' strrep(name, '_', ' ') ': numerical IK (ikine) vs damped least squares (DLS)']);
    fl = 1e-12;                                  % log axes cannot show 0: values below fl drawn at fl

    nexttile;
    hb = semilogy(dls.t, max(dm.e_pos_mm, fl), '-',  'Color', blue, 'LineWidth', 1.5); hold on;
    hr = semilogy(dls.t, max(ik.e_pos_mm, fl), '--', 'Color', red,  'LineWidth', 1.5); grid on;
    xlabel('t [s]'); ylabel('e_p [mm]');
    title('Position error, eq. (7.5) (values < 10^{-12} drawn at 10^{-12})');
    legend([hr hb], {'ikine', 'DLS'}, 'Location', 'best');

    nexttile;
    hb = semilogy(dls.t, max(dm.e_ori_deg, fl), '-',  'Color', blue, 'LineWidth', 1.5); hold on;
    hr = semilogy(dls.t, max(ik.e_ori_deg, fl), '--', 'Color', red,  'LineWidth', 1.5); grid on;
    xlabel('t [s]'); ylabel('e_R [deg]');
    title('Orientation error, eq. (7.6) (values < 10^{-12} drawn at 10^{-12})');
    legend([hr hb], {'ikine', 'DLS'}, 'Location', 'best');

    nexttile;
    hb = plot(dls.t, max(abs(dm.qd), [], 2), '-',  'Color', blue, 'LineWidth', 1.5); hold on;
    hr = plot(dls.t, max(abs(ik.qd), [], 2), '--', 'Color', red,  'LineWidth', 1.5); grid on;
    hl = yline(robot.qd_max, 'k:', 'LineWidth', 1.2);
    xlabel('t [s]'); ylabel('max_i |qd_i| [rad/s]');
    title('Fastest joint (central differences of q)');
    legend([hr hb hl], {'ikine', 'DLS', 'speed limit'}, 'Location', 'best');

    nexttile;
    hr = semilogy(dls.t, t_ms,  '.', 'Color', red,   'MarkerSize', 6); hold on;
    hg = semilogy(dls.t, tl_ms, '.', 'Color', green, 'MarkerSize', 6);
    hb = yline(dm.time_mean_ms, '-', 'Color', blue, 'LineWidth', 1.5);
    hs = [hr hg hb];  lab = {'ikine, toolbox', 'ikine algorithm, own code', 'DLS, own code (A3 mean)'};
    if any(fail)
        hf = semilogy(dls.t(fail), t_ms(fail), 'o', 'Color', 'k', 'MarkerSize', 5);
        hs(end+1) = hf;  lab{end+1} = 'ikine failed';
    end
    grid on; xlabel('t [s]'); ylabel('time per sample [ms]');
    title('Computation time per 100 Hz sample');
    legend(hs, lab, 'Location', 'best');
    save_fig(fig, ['A4_' name '_compare']);

    summary(end+1, :) = row(name, 'ikine',          ik, ik.time_mean_ms, ik.time_max_ms); %#ok<SAGROW>
    summary(end+1, :) = row(name, 'ikine_own_code', ik, ik.lm_mean_ms,   ik.lm_max_ms);   %#ok<SAGROW>
    summary(end+1, :) = row(name, 'DLS_own_code',   dm, dm.time_mean_ms, dm.time_max_ms); %#ok<SAGROW>
end

% Summary table for the paper (ikine_own_code has the same joint result as ikine)
fid = fopen(fullfile(root, 'results', 'A4_summary.csv'), 'w');
fprintf(fid, ['run,method,failures,max_pos_err_mm,mean_pos_err_mm,max_ori_err_deg,' ...
              'max_qd_rad_s,max_qdd_rad_s2,max_dq_rad,limit_violations,' ...
              'iterations_mean,kin_calls_mean,time_mean_ms,time_max_ms\n']);
for r = 1:size(summary, 1)
    fprintf(fid, '%s,%s,%d,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%d,%.6g,%.6g,%.6g,%.6g\n', summary{r,:});
end
fclose(fid);
fprintf('\nWrote results/A4_summary.csv (CPU: %s)\n', cpu);

if allPass
    fprintf('\nALL CHECKS PASSED\n');
else
    fprintf('\nSOME CHECKS FAILED\n');
end
diary off

%% local functions
function m = metrics(Q, p_d, pen, R_d, DH, Tt, robot, dt)
% Errors (eq. 7.5, 7.6 as in A3), finite-difference smoothness, continuity, limits
N = size(Q, 1);  m.e_pos_mm = zeros(N, 1);  m.e_ori_deg = zeros(N, 1);
for k = 1:N
    T = my_fkine(DH, Q(k,:), 0, Tt);
    m.e_pos_mm(k) = norm(T(1:3,4) - p_d(k,:)') * 1000;
    Rr = R_d' * T(1:3,1:3);
    s  = norm([Rr(3,2) - Rr(2,3); Rr(1,3) - Rr(3,1); Rr(2,1) - Rr(1,2)]) / 2;
    m.e_ori_deg(k) = rad2deg(atan2(s, (trace(Rr) - 1) / 2));
end
m.qd = zeros(N, 6);  qdd = zeros(N, 6);
for j = 1:6
    m.qd(:, j) = gradient(Q(:, j), dt);
    qdd(:, j)  = gradient(m.qd(:, j), dt);
end
m.max_pos_mm   = max(m.e_pos_mm);
m.mean_pos_mm  = mean(m.e_pos_mm);
m.max_pos_down = max(m.e_pos_mm(pen == 1));
m.max_ori_deg  = max(m.e_ori_deg);
m.max_qd  = max(abs(m.qd(:)));
m.max_qdd = max(abs(qdd(:)));
m.max_dq  = max(max(abs(diff(Q))));
m.limit_viol = sum(any(Q < robot.qlim(:,1)' | Q > robot.qlim(:,2)', 2));
m.min_margin = min(min(min(Q - robot.qlim(:,1)', robot.qlim(:,2)' - Q)));
end

function pr(label, a, b, fmt)
fprintf(['  %-34s' fmt fmt '\n'], label, a, b);
end

function r = row(name, method, m, tmean, tmax)
r = {name, method, m.failures, m.max_pos_mm, m.mean_pos_mm, m.max_ori_deg, m.max_qd, ...
     m.max_qdd, m.max_dq, m.limit_viol, m.iter_mean, m.kin_mean, tmean, tmax};
end

function allPass = report(ok, allPass)
if ok, fprintf('  -> PASS\n'); else, fprintf('  -> FAIL\n'); end
allPass = allPass && ok;
end
