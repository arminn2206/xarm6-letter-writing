function figs = plot_run(res, robot)
% PLOT_RUN  Standard plots for one run (required by the evaluation plan):
%   Figure 1: desired vs achieved pen path on the paper, position error,
%             orientation error, manipulability and damping over time
%   Figure 2: joint positions and joint velocities over time
%   res   : result struct saved by the A3 script (fields t, q, qd, pen,
%           p_d_P, p_a_P, e_pos_mm, e_ori_deg, w, lambda, name)
%   robot : struct from xarm6_model (joint and speed limits)
%   figs  : [fig1, fig2] handles (the caller saves them)

down = res.pen == 1;

%% Figure 1: path and errors
figs(1) = figure('Name', [res.name ': path and errors'], 'Position', [80 80 1100 700]);
tl = tiledlayout(2, 2, 'TileSpacing', 'compact');
title(tl, strrep(res.name, '_', ' '));

nexttile;  % path on the paper, pen-down part only
d  = res.p_d_P * 1000;  a = res.p_a_P * 1000;
dd = d;  dd(~down, :) = NaN;  aa = a;  aa(~down, :) = NaN;
plot(dd(:,1), dd(:,2), 'k--', 'LineWidth', 1.5); hold on;
plot(aa(:,1), aa(:,2), 'r-', 'LineWidth', 1);
axis equal; grid on;
xlabel('x_P [mm]'); ylabel('y_P [mm]');
legend('desired', 'achieved', 'Location', 'best');
title('Pen path on the paper (pen down)');

nexttile;
plot(res.t, res.e_pos_mm, 'b-'); grid on;
xlabel('t [s]'); ylabel('e_p [mm]');
title('Position error, Lecture 4 eq. (7.5)');

nexttile;
plot(res.t, res.e_ori_deg, 'm-'); grid on;
xlabel('t [s]'); ylabel('e_R [deg]');
title('Orientation error, Lecture 4 eq. (7.6)');

nexttile;
yyaxis left;  plot(res.t, res.w, '-');      ylabel('w = |det J|');
yyaxis right; plot(res.t, res.lambda, '-'); ylabel('\lambda');
grid on; xlabel('t [s]');
title('Manipulability and damping');

%% Figure 2: joints
figs(2) = figure('Name', [res.name ': joints'], 'Position', [120 40 1000 900]);
tl2 = tiledlayout(6, 2, 'TileSpacing', 'compact');
title(tl2, [strrep(res.name, '_', ' ') ': joint positions and velocities']);
for j = 1:6
    margin = min(min(res.q(:,j) - robot.qlim(j,1)), min(robot.qlim(j,2) - res.q(:,j)));
    nexttile;
    plot(res.t, res.q(:,j), 'b-'); grid on;
    yl = ylim;                                  % a joint that barely moves would be
    if diff(yl) < 0.02, ylim(mean(yl) + [-0.05 0.05]); end   % zoomed to round-off
    ylabel(sprintf('q_%d [rad]', j));
    title(sprintf('limit margin %.2f rad', margin), 'FontWeight', 'normal');
    if j == 6, xlabel('t [s]'); end

    nexttile;
    plot(res.t, res.qd(:,j), 'b-'); hold on; grid on;
    yline( robot.qd_max, 'r--');
    yline(-robot.qd_max, 'r--');
    ylim([-1 1] * max(1.2*robot.qd_max, 1.05*max(abs(res.qd(:,j)))));  % limits visible
    ylabel(sprintf('qd_%d [rad/s]', j));
    if j == 6, xlabel('t [s]'); end
end
end
