%% RUN_ALL  Re-run every task script in order (from the repo's matlab folder).
% Every script saves its own output text and figures in ../results/ and its
% data in ../config/ and ../traj/, so after this the project folder is complete.
% Takes about 1-2 minutes. Run:   run_all
A1_check_model      % robot model + pen tool
A2_check_jacobian   % Jacobian
A9_T0P_and_dummy    % nominal paper frame, writing home, dummy trajectory
A3_line_circle      % damped least squares IK: line, circle, reach failure
fprintf('\nrun_all finished: see the results, traj and config folders.\n');
