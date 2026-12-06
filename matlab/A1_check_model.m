%% A1 - xArm6 model with pen tool: verification script
% Topic 8 seminar (Robotics Fundamentals, ETF Sarajevo 2026/27), task A1.
% Needs: my_fkine.m, xarm6_model.m in the same folder; Robotics Toolbox (Corke).
% Run:   A1_check_model     (from the folder that holds the three files)
%
% Checks
%   1. q = 0           -> flange at (207, 0, 112) mm, flange z axis (0, 0, -1)
%   2. lab home pose   -> flange at (228, 0, 133) mm, flange z axis (1, 0, 0)
%   3. 5 random poses inside the joint limits: my_fkine vs toolbox fkine,
%      flange and pen tip, difference norm should be ~1e-15
%   4. tool check: pen tip - flange = L_pen * (flange z axis)
%   5. pictures: own sketch and toolbox plot; teach window for exploring
%
% Writes: ../results/A1_output.txt, A1_sketch_q0.png, A1_sketch_home.png,
%         A1_toolbox_q0.png

clear; clc; close all;
start_log('A1');                       % Command Window output -> results/A1_output.txt

L_pen = 0.20;                           % [m] NOMINAL - replace with measured value (D4)
[robot, xarm] = xarm6_model(L_pen);
DH = robot.DH;
tol_mm  = 1e-6;                         % [mm] for the analytic checks 1, 2, 4
tol_rtb = 1e-12;                        % for the toolbox comparison (expect ~1e-15)
allPass = true;

disp(xarm);                             % prints the toolbox DH table: compare with xarm6_model.m

%% Check 1: zero configuration
q0  = zeros(1, 6);
Tf0 = my_fkine(DH, q0);                       % flange
Tp0 = my_fkine(DH, q0, 0, robot.T_tool);      % pen tip
p_exp = [207; 0; 112];                        % [mm] expected flange position
z_exp = [0; 0; -1];                           % expected flange z axis (pointing down)
e1 = norm(Tf0(1:3,4)*1000 - p_exp) + norm(Tf0(1:3,3) - z_exp)*1000;
fprintf('\nCheck 1: q = 0\n');
fprintf('  flange  [mm]: %9.4f %9.4f %9.4f   (expected 207, 0, 112)\n', Tf0(1:3,4)*1000);
fprintf('  z axis      : %9.4f %9.4f %9.4f   (expected 0, 0, -1)\n', Tf0(1:3,3));
fprintf('  pen tip [mm]: %9.4f %9.4f %9.4f   (expected 207, 0, %g)\n', Tp0(1:3,4)*1000, 112 - L_pen*1000);
allPass = report(e1 < tol_mm, allPass);

%% Check 2: lab home configuration (xarm6-etf-lab)
qh  = [0, 0, 0, pi, pi/2, 0];
Tfh = my_fkine(DH, qh);
e2 = norm(Tfh(1:3,4)*1000 - [228; 0; 133]) + norm(Tfh(1:3,3) - [1; 0; 0])*1000;
fprintf('\nCheck 2: q = [0 0 0 pi pi/2 0]\n');
fprintf('  flange  [mm]: %9.4f %9.4f %9.4f   (expected 228, 0, 133)\n', Tfh(1:3,4)*1000);
fprintf('  z axis      : %9.4f %9.4f %9.4f   (expected 1, 0, 0 -> pen horizontal)\n', Tfh(1:3,3));
allPass = report(e2 < tol_mm, allPass);

%% Check 3: 5 random configurations inside the joint limits vs Robotics Toolbox
rng(1);                                        % same random poses on every run
fprintf('\nCheck 3: my_fkine vs toolbox fkine (norm of 4x4 difference, metres)\n');
fprintf('   #   flange      pen tip     q [rad]\n');
for k = 1:5
    q = (robot.qlim(:,1) + rand(6,1) .* (robot.qlim(:,2) - robot.qlim(:,1)))';

    % own model
    Tf_my = my_fkine(DH, q);
    Tp_my = my_fkine(DH, q, 0, robot.T_tool);

    % toolbox: with tool = pen tip; flange by temporarily removing the tool.
    % Toolbox 10.4 returns an SE3 object; .T is its 4x4 matrix (as in Lab 1).
    Tp_rtb = xarm.fkine(q).T;
    xarm.tool = eye(4);
    Tf_rtb = xarm.fkine(q).T;
    xarm.tool = robot.T_tool;

    ef = norm(Tf_my - Tf_rtb);
    ep = norm(Tp_my - Tp_rtb);
    fprintf('  %2d   %.2e    %.2e    [%s]\n', k, ef, ep, sprintf('%6.3f ', q));
    allPass = report(ef < tol_rtb && ep < tol_rtb, allPass);
end

%% Check 4: tool transform = translation L_pen along the flange z axis
q = [0.3, -0.5, -0.8, 0.4, 1.0, -0.2];         % any configuration works
Tf = my_fkine(DH, q);
Tp = my_fkine(DH, q, 0, robot.T_tool);
e4 = norm((Tp(1:3,4) - Tf(1:3,4)) - L_pen*Tf(1:3,3))*1000 + norm(Tp(1:3,1:3) - Tf(1:3,1:3))*1000;
fprintf('\nCheck 4: pen tip - flange = L_pen * z_flange, same orientation\n');
fprintf('  error [mm]: %.2e\n', e4);
allPass = report(e4 < tol_mm, allPass);

%% Summary
if allPass
    fprintf('\nALL CHECKS PASSED\n');
else
    fprintf('\nSOME CHECKS FAILED - do not continue to A2 before fixing them\n');
end

%% Check 5: pictures
my_fkine(DH, q0, 1, robot.T_tool); title('own sketch, q = 0 (pen points down)');
save_fig(gcf, 'A1_sketch_q0');
my_fkine(DH, qh, 1, robot.T_tool); title('own sketch, home [0 0 0 \pi \pi/2 0]');
save_fig(gcf, 'A1_sketch_home');

figure;
xarm.plot(q0);                                 % same pose as the first sketch
save_fig(gcf, 'A1_toolbox_q0');
% Explore by hand (uncomment): sliders show joints in degrees,
% x y z of the PEN TIP (tool included) in metres.
% xarm.teach(q0);

diary off

%% local function (MATLAB R2016b or newer)
function allPass = report(ok, allPass)
if ok
    fprintf('  -> PASS\n');
else
    fprintf('  -> FAIL\n');
end
allPass = allPass && ok;
end
