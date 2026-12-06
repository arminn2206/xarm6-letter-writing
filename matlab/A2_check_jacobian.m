%% A2: Jacobian of the xArm6 with the pen tool, verification script
% Topic 8 seminar, task A2. Due 13 Dec 2026.
% Needs (same folder): my_jacob.m, my_fkine.m, xarm6_model.m; Robotics Toolbox 10.4.
% Run from the repo's matlab folder:   A2_check_jacobian
%
% Checks
%   1. my_jacob vs toolbox jacob0, flange and pen tip, 5 random poses (~1e-15)
%   2. central-difference check (Lab 2 method), linear AND angular velocity,
%      at the writing home and at the 5 random poses
%   3. tool relation: J_pen = [I -skew(r); 0 I] * J_flange, r = L_pen * z_flange
%      (a point further out on the same rigid body)
%
% Writes: ../results/A2_output.txt

clear; clc; close all;
start_log('A2');                       % Command Window output -> results/A2_output.txt

here = fileparts(mfilename('fullpath'));
L_pen = 0.20;                                  % [m] NOMINAL
[robot, xarm] = xarm6_model(L_pen);
DH = robot.DH;  Tt = robot.T_tool;
allPass = true;

% Test poses: writing home (from A9) + 5 random poses inside the joint limits
q_home = readmatrix(fullfile(fileparts(here), 'config', 'q_write_home.csv'));
rng(2);
Q = [q_home; (robot.qlim(:,1) + rand(6,5) .* (robot.qlim(:,2) - robot.qlim(:,1)))'];
names = {'home', 'rand1', 'rand2', 'rand3', 'rand4', 'rand5'};

%% Check 1: my_jacob vs toolbox jacob0
% jacob0 gives [v; w] of the tool frame in the base frame and includes
% xarm.tool, so the flange is compared with the tool removed temporarily.
fprintf('Check 1: my_jacob vs jacob0 (norm of 6x6 difference)\n');
fprintf('  pose     flange      pen tip\n');
for k = 1:size(Q,1)
    q = Q(k,:);
    Jp_rtb = xarm.jacob0(q);
    xarm.tool = eye(4);  Jf_rtb = xarm.jacob0(q);  xarm.tool = Tt;
    ef = norm(my_jacob(DH, q) - Jf_rtb);
    ep = norm(my_jacob(DH, q, Tt) - Jp_rtb);
    fprintf('  %-6s   %.2e    %.2e\n', names{k}, ef, ep);
    allPass = report(ef < 1e-12 && ep < 1e-12, allPass);
end

%% Check 2: central differences (Lab 2, eq. 6), independent of any Jacobian code
% Move all joints a tiny step h along a test direction qd and back:
%   v_num = (p(q + h*qd) - p(q - h*qd)) / (2h)
%   w_num from the small rotation  R(q + h*qd) * R(q - h*qd)'  ~  I + skew(w)*2h
% Both must equal J * qd.
fprintf('\nCheck 2: J*qd vs central differences (pen tip), h = 1e-6\n');
fprintf('  pose     |v error| [m/s]   |w error| [rad/s]\n');
h = 1e-6;
for k = 1:size(Q,1)
    q  = Q(k,:);
    qd = [0.5 -0.3 0.8 -0.6 0.4 0.7];          % any test joint velocity [rad/s]
    Tp = my_fkine(DH, q + h*qd, 0, Tt);
    Tm = my_fkine(DH, q - h*qd, 0, Tt);
    v_num = (Tp(1:3,4) - Tm(1:3,4)) / (2*h);
    dR = Tp(1:3,1:3) * Tm(1:3,1:3)';
    w_num = [dR(3,2) - dR(2,3); dR(1,3) - dR(3,1); dR(2,1) - dR(1,2)] / 2 / (2*h);
    Vj = my_jacob(DH, q, Tt) * qd';
    ev = norm(Vj(1:3) - v_num);
    ew = norm(Vj(4:6) - w_num);
    fprintf('  %-6s   %.2e          %.2e\n', names{k}, ev, ew);
    allPass = report(ev < 1e-7 && ew < 1e-7, allPass);
end

%% Check 3: pen Jacobian from the flange Jacobian (rigid body)
% v_pen = v_flange + w x r = v_flange - r x w   ->   Jv_pen = Jv_fl - skew(r)*Jw_fl
fprintf('\nCheck 3: J_pen = [I -skew(r); 0 I] * J_flange\n');
skew = @(a) [0 -a(3) a(2); a(3) 0 -a(1); -a(2) a(1) 0];
e3 = 0;
for k = 1:size(Q,1)
    q  = Q(k,:);
    Tf = my_fkine(DH, q);
    r  = L_pen * Tf(1:3,3);                    % flange -> pen tip, in {0}
    Jf = my_jacob(DH, q);
    e3 = max(e3, norm(my_jacob(DH, q, Tt) - [eye(3), -skew(r); zeros(3), eye(3)] * Jf));
end
fprintf('  max error over %d poses: %.2e\n', size(Q,1), e3);
allPass = report(e3 < 1e-12, allPass);

%% Information: how far the writing home is from a singularity
% Singular values of J: the smallest one going to 0 means the pen can no longer
% move in some direction (Lecture 5). Units are mixed (m and rad), so compare
% only between poses, not against an absolute threshold.
s = svd(my_jacob(DH, q_home, Tt));
fprintf('\nWriting home: singular values of J = %s\n', sprintf('%.4f ', s));
fprintf('  manipulability sqrt(det(J*J'')) = %.4f\n', prod(s));

if allPass
    fprintf('\nALL CHECKS PASSED\n');
else
    fprintf('\nSOME CHECKS FAILED - do not continue to A3 before fixing them\n');
end
diary off

%% local function
function allPass = report(ok, allPass)
if ok, fprintf('  -> PASS\n'); else, fprintf('  -> FAIL\n'); end
allPass = allPass && ok;
end
