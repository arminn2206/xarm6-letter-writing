%% RUN_ALL  Re-run every task script in order (from the repo's matlab folder).
% Every script saves its own output text and figures in ../results/ and its
% data in ../config/ and ../traj/, so after this the project folder is complete.
% Takes a few minutes (A4's reach-failure case alone can take ~1 min). Run:   run_all
A1_check_model      % robot model + pen tool
A2_check_jacobian   % Jacobian
A9_T0P_and_dummy    % nominal paper frame, writing home, dummy trajectory
A3_line_circle      % damped least squares IK: line, circle, reach failure
A4_ikine_baseline   % numerical IK baseline (toolbox ikine) vs damped least squares
A5_dmp_learning     % DMP learning of a, c, o; K on validation, test error, placement, end-to-end
A6_learning_baseline % baseline: replay of one demonstration vs the DMP (shape, smoothness, speed)
fprintf('\nrun_all finished: see the results, traj and config folders.\n');
